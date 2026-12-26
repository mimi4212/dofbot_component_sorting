// DOFBOT 机械臂数字孪生控制台前端逻辑
// 依赖：three.js r160 + OrbitControls + STLLoader（全部本地离线文件 /static/vendor）
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

const $ = (id) => document.getElementById(id);
const DEG2RAD = Math.PI / 180;

// ------------------------------------------------------------ 全局数据
let state = null;                       // 服务端最新状态
const disp = [92, 130, 0, 0, 90];       // 3D 显示用的平滑关节角（舵机角度）
let dispGrip = 30;
let pickedPixel = null;                 // {u, v} 画面上选中的像素点
const lastDragAt = [0, 0, 0, 0, 0, 0];  // 各滑块最近一次拖动时间（避免状态刷新回弹）

// 一键抓取（识别当前摆放的元件，编号 1–6）
let graspTargets = [];
let selectedTarget = null;
let graspRunId = null;
let lastGraspSeq = 0;
let graspSeenOnce = false;
let lastGraspResult = null;
let graspDetecting = false;
let graspDetectMsg = '尚未识别，点击「刷新识别」';

// ------------------------------------------------------------ 日志
function log(msg, cls = '') {
  const el = $('log');
  const now = new Date();
  const t = now.toTimeString().slice(0, 8);
  const div = document.createElement('div');
  if (cls) div.className = cls;
  div.innerHTML = `<span class="t">[${t}]</span> ${escapeHtml(msg)}`;
  el.prepend(div);
  while (el.childElementCount > 120) el.removeChild(el.lastChild);
}
function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}

async function postJSON(url, body) {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body || {}),
  });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return res.json();
}

// ------------------------------------------------------------ Three.js 场景
const wrap = $('canvas-wrap');
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
renderer.setSize(wrap.clientWidth, wrap.clientHeight);
wrap.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0d1728);
scene.fog = new THREE.Fog(0x0d1728, 1.8, 4.2);

const camera = new THREE.PerspectiveCamera(42, wrap.clientWidth / Math.max(1, wrap.clientHeight), 0.01, 30);
camera.up.set(0, 0, 1);
camera.position.set(0.62, -0.46, 0.46);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0, 0.10, 0.10);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.minDistance = 0.15;
controls.maxDistance = 2.0;
controls.update();

scene.add(new THREE.HemisphereLight(0xe6efff, 0x16202f, 1.25));
const keyLight = new THREE.DirectionalLight(0xffffff, 1.7);
keyLight.position.set(0.5, -0.7, 0.95);
scene.add(keyLight);
const rimLight = new THREE.DirectionalLight(0x7fa8ff, 0.55);
rimLight.position.set(-0.6, 0.5, 0.35);
scene.add(rimLight);

// 地面网格（机器人基座坐标系 z=0 平面，1 格 = 25mm）
const grid = new THREE.GridHelper(1.0, 40, 0x33507f, 0x1b2c49);
grid.rotation.x = Math.PI / 2;
scene.add(grid);

// 基座坐标轴（X 红 / Y 绿 / Z 蓝，长度 120mm）
const axes = new THREE.AxesHelper(0.12);
scene.add(axes);

// 夹爪尖端 TCP 标记（实时位置）
const tcpMarker = new THREE.Mesh(
  new THREE.SphereGeometry(0.0065, 18, 18),
  new THREE.MeshBasicMaterial({ color: 0xff5566 })
);
tcpMarker.position.set(0, 0.25, 0.0);
scene.add(tcpMarker);
const tcpHalo = new THREE.Mesh(
  new THREE.RingGeometry(0.009, 0.013, 32),
  new THREE.MeshBasicMaterial({ color: 0xff8899, side: THREE.DoubleSide, transparent: true, opacity: 0.6 })
);
tcpMarker.add(tcpHalo);
// 让圆环平躺（XY 平面），tcpMarker 在 z=0 处
tcpHalo.rotation.x = 0; // RingGeometry 默认在 XY 平面，正合适

// ------------------------------------------------------------ 机器人 URDF 构建
const robotRoot = new THREE.Group();
scene.add(robotRoot);
const jointObjs = {};       // jointName -> { rot: Group, axis: Vector3 }
const gripperPads = [];
const linkGroups = {};

function rpyToQuat(r, p, y) {
  const qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), r);
  const qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), p);
  const qz = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), y);
  return qz.multiply(qy).multiply(qx);
}

async function buildRobot() {
  const res = await fetch('/api/robot');
  const data = await res.json();
  if (!data.ok) throw new Error(data.error || '加载 URDF 失败');
  const xml = new DOMParser().parseFromString(data.urdf, 'text/xml');
  const linkEls = [...xml.querySelectorAll('robot > link')];
  const jointEls = [...xml.querySelectorAll('robot > joint')];
  const loader = new STLLoader();
  const meshTasks = [];

  for (const le of linkEls) {
    const name = le.getAttribute('name');
    const g = new THREE.Group();
    g.name = name;
    linkGroups[name] = g;
    const vis = le.querySelector('visual');
    if (!vis) continue;
    let color = 0x9aa7b8;
    const colEl = vis.querySelector('material color');
    if (colEl) {
      const rgba = (colEl.getAttribute('rgba') || '').split(/\s+/).map(Number);
      if (rgba.length >= 3 && rgba.slice(0, 3).every(Number.isFinite)) {
        color = new THREE.Color(rgba[0], rgba[1], rgba[2]);
      }
    }
    const meshEl = vis.querySelector('geometry mesh');
    if (!meshEl) continue;
    const file = meshEl.getAttribute('filename').split('/').pop();
    meshTasks.push(
      loader.loadAsync('/api/mesh/' + encodeURIComponent(file)).then((geo) => {
        const mat = new THREE.MeshStandardMaterial({ color, metalness: 0.28, roughness: 0.52 });
        const mesh = new THREE.Mesh(geo, mat);
        mesh.name = name + '_mesh';
        g.add(mesh);
        return file;
      })
    );
  }

  // 关节链
  robotRoot.add(linkGroups['base_link']);
  for (const je of jointEls) {
    const name = je.getAttribute('name');
    const parent = je.querySelector('parent')?.getAttribute('link');
    const child = je.querySelector('child')?.getAttribute('link');
    if (!parent || !child || !linkGroups[parent] || !linkGroups[child]) continue;
    const originEl = je.querySelector('origin');
    const xyz = (originEl?.getAttribute('xyz') || '0 0 0').split(/\s+/).map(Number);
    const rpy = (originEl?.getAttribute('rpy') || '0 0 0').split(/\s+/).map(Number);
    const axisEl = je.querySelector('axis');
    const axis = (axisEl?.getAttribute('xyz') || '0 0 1').split(/\s+/).map(Number);

    const orig = new THREE.Group();
    orig.position.set(xyz[0], xyz[1], xyz[2]);
    orig.quaternion.copy(rpyToQuat(rpy[0], rpy[1], rpy[2]));
    const rot = new THREE.Group();
    orig.add(rot);
    rot.add(linkGroups[child]);
    linkGroups[parent].add(orig);
    jointObjs[name] = { rot, axis: new THREE.Vector3(axis[0], axis[1], axis[2]).normalize() };
  }

  // link5 是最后一个连杆（URDF 里没有独立夹爪指节），加两个橙色指示块表示夹爪开合
  if (linkGroups['link5']) {
    const padGeo = new THREE.BoxGeometry(0.006, 0.018, 0.026);
    const padMat = new THREE.MeshStandardMaterial({
      color: 0xffb347, emissive: 0x8a5200, emissiveIntensity: 0.55, metalness: 0.2, roughness: 0.5,
    });
    for (const s of [-1, 1]) {
      const pad = new THREE.Mesh(padGeo, padMat);
      pad.position.set(s * 0.02, 0.0, 0.098);
      linkGroups['link5'].add(pad);
      gripperPads.push({ mesh: pad, sign: s });
    }
  }

  const loaded = await Promise.all(meshTasks);
  return loaded.length;
}

function applyJoints(servo5, grip) {
  for (let i = 0; i < 5; i++) {
    const j = jointObjs['joint' + (i + 1)];
    if (j) j.rot.setRotationFromAxisAngle(j.axis, (servo5[i] - 90) * DEG2RAD);
  }
  // 夹爪：30° 全开 → 半间距 24mm；150° 全闭 → 半间距 12mm
  const t = Math.min(1, Math.max(0, (grip - 30) / 120));
  const sep = 0.024 - t * 0.012;
  for (const p of gripperPads) p.mesh.position.x = p.sign * sep;
}

// ------------------------------------------------------------ 关节滑条 UI
const sliderEls = [];
function buildSliders() {
  const box = $('joint-sliders');
  for (let i = 0; i < 5; i++) {
    const row = document.createElement('div');
    row.className = 'jrow';
    row.innerHTML = `<span class="jname">J${i + 1}</span>
      <input type="range" min="0" max="180" step="1" value="90" data-servo="${i + 1}">
      <span class="jval">--</span>`;
    const input = row.querySelector('input');
    const val = row.querySelector('.jval');
    input.addEventListener('input', () => {
      const angle = Number(input.value);
      val.textContent = `${angle}°`;
      lastDragAt[i] = performance.now();
      queueJog(i + 1, angle);
    });
    box.appendChild(row);
    sliderEls.push({ input, val });
  }
  const grip = $('grip-slider');
  grip.addEventListener('input', () => {
    const angle = Number(grip.value);
    $('grip-val').textContent = `${angle}°`;
    lastDragAt[5] = performance.now();
    queueJog(6, angle);
  });
}

// ------------------------------------------------------------ 点动发送（合并最新值，串行）
let jogPending = null;
let jogBusy = false;
async function queueJog(servo, angle) {
  jogPending = { servo, angle };
  if (jogBusy) return;
  jogBusy = true;
  try {
    while (jogPending) {
      const job = jogPending;
      jogPending = null;
      try {
        const r = await postJSON('/api/joint', { servo: job.servo, angle: job.angle, time_ms: 250 });
        if (!r.ok && r.error && !/正在执行动作/.test(r.error)) log('⚠️ ' + r.error, 'warn');
      } catch (e) {
        log('⚠️ 点动请求失败: ' + e.message, 'err');
      }
      await new Promise((res) => setTimeout(res, 60));
    }
  } finally {
    jogBusy = false;
  }
}

// ------------------------------------------------------------ 状态同步
function setChip(el, text, cls) {
  el.textContent = text;
  el.className = 'chip' + (cls ? ' ' + cls : '');
}

function updateControlDisabled(s) {
  const graspActive = !!(s.grasp && s.grasp.active);
  const locked = s.estop || !s.arm_ready || s.moving || graspActive;
  for (const sl of sliderEls) sl.input.disabled = locked;
  $('grip-slider').disabled = locked;
  $('btn-home').disabled = locked;
  $('btn-ik-go').disabled = locked;
  $('btn-ik-preview').disabled = !!s.estop;
  $('btn-fit').disabled = s.teach_count < 4;
  $('btn-teach').disabled = !pickedPixel || !s.arm_ready || s.estop;
  $('btn-estop').disabled = s.estop;
  $('btn-estop-clear').classList.toggle('hidden', !s.estop);
  document.body.classList.toggle('estop-on', !!s.estop);
  document.querySelectorAll('.step-btn').forEach((b) => { b.disabled = locked; });

  // 一键抓取控件：未选目标也允许点击「开始抓取」，由点击处理给出提示
  $('btn-grasp-start').disabled = graspActive || graspDetecting;
  $('btn-grasp-stop').disabled = !graspActive;
  $('btn-grasp-detect').disabled = graspActive || graspDetecting;
  document.querySelectorAll('.target-btn').forEach((b) => {
    b.disabled = graspActive || graspDetecting;
  });
}

function onState(s) {
  state = s;
  // 状态徽标
  setChip($('chip-arm'), s.arm_ready ? '机械臂就绪' : '机械臂未就绪', s.arm_ready ? 'ok' : (s.arm_error ? 'bad' : 'warn'));
  setChip($('chip-kin'), s.kin_ready ? '运动学在线' : '运动学离线', s.kin_ready ? 'ok' : 'warn');
  setChip($('chip-cam'), s.camera.ok ? '摄像头在线' : '摄像头离线', s.camera.ok ? 'ok' : 'warn');
  setChip($('chip-move'), s.estop ? '已急停' : (s.moving ? '动作中' : '空闲'), s.estop ? 'bad' : (s.moving ? 'warn' : 'ok'));

  // TCP 显示
  if (s.tcp) {
    $('tcp-hint').textContent =
      `TCP（夹爪尖端）: x=${s.tcp[0].toFixed(4)}  y=${s.tcp[1].toFixed(4)}  z=${s.tcp[2].toFixed(4)} m`;
    tcpMarker.position.set(s.tcp[0], s.tcp[1], Math.max(0, s.tcp[2]));
  }

  // 滑条回显（用户正在拖动时不覆盖）
  const now = performance.now();
  for (let i = 0; i < 5; i++) {
    if (now - lastDragAt[i] > 450) {
      const v = Math.round(s.joints[i]);
      if (document.activeElement !== sliderEls[i].input || !s.moving) {
        sliderEls[i].input.value = v;
        sliderEls[i].val.textContent = `${v}°`;
      }
    }
  }
  if (now - lastDragAt[5] > 450) {
    $('grip-slider').value = Math.round(s.joints[5]);
    $('grip-val').textContent = `${Math.round(s.joints[5])}°`;
  }

  // 标定信息
  $('teach-info').textContent = `标定点: ${s.teach_count}`;
  $('calib-info').textContent = s.calibrated && s.calibration
    ? `✔ 已标定：${s.calibration.n} 点，RMSE ≈ ${s.calibration.rmse_mm} mm`
    : '尚未拟合标定矩阵';

  if (s.grasp) onGraspState(s.grasp);
  updateControlDisabled(s);
}

// ------------------------------------------------------------ 一键抓取
async function detectGraspTargets(showLog = true) {
  if (graspDetecting) return;
  if (state && state.grasp && state.grasp.active) {
    if (showLog) log('⚠️ 抓取进行中，暂不能刷新识别', 'warn');
    return;
  }
  graspDetecting = true;
  graspDetectMsg = '识别中…';
  renderGraspTargets();
  if (state) updateControlDisabled(state);
  try {
    const res = await fetch('/api/grasp/detect', { method: 'POST' });
    const data = await res.json();
    if (!data.ok) throw new Error(data.error || '识别失败');
    graspTargets = data.targets || [];
    selectedTarget = null;
    const timeStr = new Date().toTimeString().slice(0, 8);
    graspDetectMsg = graspTargets.length
      ? `识别到 ${graspTargets.length} 个元件（${timeStr}）`
      : `未识别到元件（${timeStr}）`;
    if (showLog) {
      if (graspTargets.length) {
        log(`🔍 识别到 ${graspTargets.length} 个元件：` + graspTargets.map((t) => `#${t.id} ${t.class_label}`).join('、'));
      } else {
        log('🔍 画面中未识别到元件，请调整摆放后点击「刷新识别」', 'warn');
      }
    }
  } catch (e) {
    graspTargets = [];
    selectedTarget = null;
    graspDetectMsg = '识别失败：' + e.message;
    log(`⚠️ 元件识别失败：${e.message}`, 'warn');
  } finally {
    graspDetecting = false;
    renderGraspTargets();
    updateGraspTargetInfo();
    if (state) updateControlDisabled(state);
  }
}

function renderGraspTargets() {
  const box = $('grasp-targets');
  $('grasp-detect-info').textContent = graspDetectMsg;
  if (graspDetecting) {
    box.innerHTML = '<span class="target-empty">正在识别当前画面，请稍候…</span>';
    renderCameraDetections();
    return;
  }
  if (!graspTargets.length) {
    box.innerHTML = '<span class="target-empty">未识别到元件，请摆放好元件后点击「刷新识别」</span>';
    renderCameraDetections();
    return;
  }
  const active = !!(state && state.grasp && state.grasp.active);
  box.innerHTML = '';
  graspTargets.forEach((t) => {
    const btn = document.createElement('button');
    btn.className = 'target-btn' + (selectedTarget === t.id ? ' selected' : '');
    btn.dataset.id = t.id;
    btn.disabled = active || graspDetecting;
    btn.title = `目标 #${t.id} ${t.class_label}：世界坐标 (${t.x.toFixed(4)}, ${t.y.toFixed(4)}) → ${t.place_label}`;
    btn.innerHTML = `<span class="tid">${t.id}. ${escapeHtml(t.class_label)}</span>`
      + `<span class="tsub">(${t.x.toFixed(3)}, ${t.y.toFixed(3)})</span>`;
    btn.addEventListener('click', () => selectGraspTarget(t.id));
    box.appendChild(btn);
  });
  renderCameraDetections();
}

function renderCameraDetections() {
  const layer = $('cam-detections');
  if (!layer) return;
  layer.innerHTML = '';
  if (graspDetecting) return;
  graspTargets.forEach((t) => {
    const bb = t.bbox || [t.cx - t.w_px / 2, t.cy - t.h_px / 2, t.cx + t.w_px / 2, t.cy + t.h_px / 2];
    const box = document.createElement('div');
    box.className = 'det-box' + (selectedTarget === t.id ? ' selected' : '');
    box.style.left = Math.max(0, Math.min(100, bb[0] / 640 * 100)) + '%';
    box.style.top = Math.max(0, Math.min(100, bb[1] / 480 * 100)) + '%';
    box.style.width = Math.max(1, Math.min(100, (bb[2] - bb[0]) / 640 * 100)) + '%';
    box.style.height = Math.max(1, Math.min(100, (bb[3] - bb[1]) / 480 * 100)) + '%';
    box.innerHTML = `<span class="det-tag">${t.id} ${escapeHtml(t.class_label)}</span>`;
    layer.appendChild(box);
  });
}

function selectGraspTarget(id) {
  if ((state && state.grasp && state.grasp.active) || graspDetecting) return;
  const t = graspTargets.find((x) => x.id === id);
  if (!t) return;
  selectedTarget = id;
  renderGraspTargets();
  updateGraspTargetInfo();
  log(`已选择 目标 #${t.id}（${t.class_label}）：世界坐标 (${t.x.toFixed(4)}, ${t.y.toFixed(4)}) → ${t.place_label}`);
}

function updateGraspTargetInfo() {
  const t = graspTargets.find((x) => x.id === selectedTarget);
  $('grasp-target-info').textContent = t
    ? `${t.label} · ${t.class_label} · (${t.x.toFixed(4)}, ${t.y.toFixed(4)}) → ${t.place_label}`
    : '未选择目标';
}

function onGraspState(g) {
  const active = !!g.active;
  let prevResult = lastGraspResult;
  // 首次连接只显示当前状态，不回放历史日志；新任务（run_id 变化）从 seq=0 开始接收
  if (!graspSeenOnce) {
    graspSeenOnce = true;
    graspRunId = g.run_id;
    lastGraspSeq = (g.events || []).reduce((m, e) => Math.max(m, e.seq || 0), 0);
    prevResult = g.result;
  } else if (g.run_id !== graspRunId) {
    graspRunId = g.run_id;
    lastGraspSeq = 0;
    prevResult = g.result;
  }
  lastGraspResult = g.result;
  for (const ev of (g.events || [])) {
    if ((ev.seq || 0) > lastGraspSeq) {
      lastGraspSeq = ev.seq;
      const prefix = ev.target_id != null ? `目标#${ev.target_id} ` : '';
      log(`${prefix}${ev.msg}`, ev.level || '');
    }
  }

  const total = g.step_total || 7;
  const step = Math.max(0, Math.min(total, g.step || 0));
  $('grasp-progress').textContent = `${step}/${total}`;
  $('grasp-bar').style.width = `${(step / total) * 100}%`;
  if (active) {
    $('grasp-step').textContent = `当前步骤 ${step}/${total}：${g.step_label || '准备中'}`;
  } else if (g.result === 'success') {
    $('grasp-step').textContent = `✅ ${g.result_text || '抓取完成'}`;
  } else if (g.result === 'stopped') {
    $('grasp-step').textContent = `⏹ ${g.result_text || '已停止'}`;
  } else if (g.result === 'error') {
    $('grasp-step').textContent = `❌ ${g.result_text || '抓取失败'}`;
  } else {
    $('grasp-step').textContent = '当前步骤：空闲';
    $('grasp-bar').style.width = '0%';
  }
  // 一次抓取成功后自动重新识别画面中剩余的元件（等待机械臂停稳）
  if (!active && g.result === 'success' && prevResult === 'running') {
    setTimeout(() => {
      if (!graspDetecting && !(state && state.grasp && state.grasp.active)) {
        detectGraspTargets(true);
      }
    }, 600);
  }
}

function connectEvents() {
  const es = new EventSource('/api/events');
  es.onmessage = (ev) => {
    try { onState(JSON.parse(ev.data)); } catch (e) { /* ignore */ }
  };
  es.onerror = () => {
    setChip($('chip-arm'), '连接中断，重连中…', 'bad');
  };
}

// ------------------------------------------------------------ 摄像头交互
function initCamera() {
  const img = $('camera');
  const marker = $('cam-marker');
  img.addEventListener('click', (e) => {
    const rect = img.getBoundingClientRect();
    const fx = (e.clientX - rect.left) / rect.width;
    const fy = (e.clientY - rect.top) / rect.height;
    if (fx < 0 || fx > 1 || fy < 0 || fy > 1) return;
    pickedPixel = { u: Math.round(fx * 640), v: Math.round(fy * 480) };
    marker.style.left = (fx * 100) + '%';
    marker.style.top = (fy * 100) + '%';
    marker.classList.remove('hidden');
    $('pixel-label').textContent = `像素: (${pickedPixel.u}, ${pickedPixel.v})`;
    if (state) updateControlDisabled(state);
  });
  setInterval(() => {
    $('cam-fallback').style.display = img.naturalWidth > 0 ? 'none' : 'flex';
  }, 500);
}

// ------------------------------------------------------------ 按钮事件
function initButtons() {
  $('btn-teach').addEventListener('click', async () => {
    if (!pickedPixel) return;
    try {
      const r = await postJSON('/api/teach_point', pickedPixel);
      if (r.ok) {
        log(`已记录标定点 #${r.count}: 像素(${pickedPixel.u}, ${pickedPixel.v}) ↔ TCP(${r.tcp.map((v) => v.toFixed(4)).join(', ')})`);
      } else {
        log('⚠️ ' + r.error, 'warn');
      }
    } catch (e) { log('⚠️ 记录失败: ' + e.message, 'err'); }
  });

  $('btn-fit').addEventListener('click', async () => {
    try {
      const r = await postJSON('/api/calibrate/fit', {});
      if (r.ok) {
        log(`✔ 标定拟合完成：${r.n} 点，RMSE=${r.rmse_mm.toFixed(2)}mm，最大误差=${r.max_err_mm.toFixed(2)}mm`);
        $('calib-info').textContent = `✔ 已标定：${r.n} 点，RMSE ≈ ${r.rmse_mm.toFixed(2)} mm，最大 ${r.max_err_mm.toFixed(2)} mm`;
        // 标定矩阵已更新，重新识别一次让元件世界坐标立即使用新标定
        if (!(state && state.grasp && state.grasp.active)) detectGraspTargets(true);
      } else {
        log('❌ 标定拟合失败: ' + r.error, 'err');
      }
    } catch (e) { log('❌ 标定拟合失败: ' + e.message, 'err'); }
  });

  $('btn-teach-clear').addEventListener('click', async () => {
    try {
      await fetch('/api/teach_points', { method: 'DELETE' });
      pickedPixel = null;
      $('cam-marker').classList.add('hidden');
      $('pixel-label').textContent = '像素: 未选择';
      log('已清空标定点');
    } catch (e) { log('⚠️ 清空失败: ' + e.message, 'err'); }
  });

  $('btn-grasp-detect').addEventListener('click', () => detectGraspTargets(true));

  $('btn-grasp-start').addEventListener('click', async () => {
    if (graspDetecting) {
      log('⚠️ 正在识别当前画面，请稍候再点击开始抓取', 'warn');
      return;
    }
    if (state && state.grasp && state.grasp.active) {
      log('⚠️ 已有抓取任务正在执行，请先停止或等待完成', 'warn');
      return;
    }
    if (!selectedTarget || !graspTargets.some((t) => t.id === selectedTarget)) {
      log('⚠️ 请先选择目标（1–6）再点击开始抓取', 'warn');
      $('grasp-step').textContent = '请先选择要抓取的元件目标（1–6）';
      return;
    }
    try {
      const r = await postJSON('/api/grasp/start', { target_id: selectedTarget });
      if (!r.ok) {
        log('⚠️ 抓取未开始：' + r.error, 'warn');
        $('grasp-step').textContent = '未能开始：' + r.error;
        return;
      }
      $('btn-grasp-stop').disabled = false;
      $('btn-grasp-start').disabled = true;
      log(`▶ 已启动一键抓取：目标 #${r.target_id}（过程中可点击「停止」中断）`);
    } catch (e) {
      log('❌ 启动抓取失败：' + e.message, 'err');
    }
  });

  $('btn-grasp-stop').addEventListener('click', async () => {
    try {
      const r = await postJSON('/api/grasp/stop', {});
      if (r.ok) log('⏹ 已发送停止指令，正在中断动作…', 'warn');
      else log('⚠️ ' + r.error, 'warn');
    } catch (e) {
      log('❌ 停止失败：' + e.message, 'err');
    }
  });

  $('btn-ik-preview').addEventListener('click', () => doIk(false));
  $('btn-ik-go').addEventListener('click', () => doIk(true));
  $('btn-home').addEventListener('click', async () => {
    try {
      const r = await postJSON('/api/home', {});
      if (r.ok) log('回初始位: ' + JSON.stringify(r.joints));
      else log('⚠️ ' + r.error, 'warn');
    } catch (e) { log('⚠️ 回初始位失败: ' + e.message, 'err'); }
  });

  document.querySelectorAll('.step-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      const dx = Number(btn.dataset.dx) / 1000;
      const dy = Number(btn.dataset.dy) / 1000;
      doStep(dx, dy);
    });
  });

  $('btn-estop').addEventListener('click', async () => {
    try { await postJSON('/api/estop', {}); log('⛔ 已急停', 'err'); } catch (e) { log('急停失败: ' + e.message, 'err'); }
  });
  $('btn-estop-clear').addEventListener('click', async () => {
    try { await postJSON('/api/estop/clear', {}); log('已解除急停'); } catch (e) { log('解除失败: ' + e.message, 'err'); }
  });
}

async function doStep(dx, dy) {
  const hoverEl = $('hover-mm');
  const hover_mm = Math.max(0, Math.min(60, parseFloat(hoverEl ? hoverEl.value : 0) || 0));
  try {
    const r = await postJSON('/api/step', { dx, dy, hover_mm });
    if (!r.ok) {
      log('⚠️ 步进失败: ' + (r.error || ''), 'warn');
      return;
    }
    log(`步进 → 目标 (${r.target[0].toFixed(4)}, ${r.target[1].toFixed(4)}) 悬停${hover_mm}mm 关节 [${r.joints.join(', ')}]` +
      (r.clipped ? ' ⚠️ 关节超限已截断' : '') + (r.notice ? ' · ' + r.notice : ''), r.clipped || r.notice ? 'warn' : '');
  } catch (e) {
    log('⚠️ 步进请求失败: ' + e.message, 'err');
  }
}

async function doIk(execute) {
  const x = parseFloat($('ik-x').value);
  const y = parseFloat($('ik-y').value);
  const z = parseFloat($('ik-z').value);
  if (![x, y, z].every(Number.isFinite)) { log('⚠️ 请输入有效的 x, y, z 数值', 'warn'); return; }
  $('ik-result').textContent = '解算中…';
  try {
    const r = await postJSON('/api/ik', { x, y, z, execute });
    if (!r.ok) {
      $('ik-result').textContent = '❌ ' + (r.error || '解算失败');
      log('❌ IK 失败: ' + r.error, 'err');
      return;
    }
    const js = r.joints.map((v) => v.toFixed(1)).join(', ');
    $('ik-result').textContent = `关节: [${js}]` + (execute ? (r.executed ? ' · 已执行' : ' · ' + (r.message || '执行失败')) : '');
    log(`${execute ? 'IK 执行' : 'IK 预览'} (${x.toFixed(3)}, ${y.toFixed(3)}, ${z}) → [${js}]` +
      (r.clipped ? ' ⚠️ 部分关节超限已截断' : '') + (execute && !r.executed ? ' · ' + r.message : ''), r.clipped ? 'warn' : '');
  } catch (e) {
    $('ik-result').textContent = '❌ ' + e.message;
    log('❌ IK 请求失败: ' + e.message, 'err');
  }
}

// ------------------------------------------------------------ 渲染循环
const clock = new THREE.Clock();
function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, clock.getDelta());
  if (state && state.joints) {
    const k = Math.min(1, dt * 6);
    for (let i = 0; i < 5; i++) disp[i] += (state.joints[i] - disp[i]) * k;
    dispGrip += (state.joints[5] - dispGrip) * k;
  }
  applyJoints(disp, dispGrip);
  // 让 TCP 圆环始终面向相机（billboard 感，简单用父节点反向旋转）
  controls.update();
  renderer.render(scene, camera);
}

function onResize() {
  const w = wrap.clientWidth;
  const h = Math.max(1, wrap.clientHeight);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
}

// ------------------------------------------------------------ 入口
async function main() {
  buildSliders();
  initCamera();
  initButtons();
  setTimeout(() => detectGraspTargets(false), 400);
  window.addEventListener('resize', onResize);
  connectEvents();
  animate();
  // 3D 模型加载（完成后隐藏提示）
  try {
    const n = await buildRobot();
    $('robot-loading').textContent = `URDF 已加载（${n} 个网格）· 模型已就绪`;
    setTimeout(() => { $('robot-loading').style.display = 'none'; }, 1500);
    log(`3D 数字孪生已加载：${n} 个 STL 网格`);
  } catch (e) {
    $('robot-loading').textContent = '3D 模型加载失败: ' + e.message;
    $('robot-loading').style.color = '#ff8a9a';
    log('❌ 3D 模型加载失败: ' + e.message, 'err');
  }
}

main();
