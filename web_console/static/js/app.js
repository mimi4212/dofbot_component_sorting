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
let graspDetectMsg = '未识别';
let sseConnected = true;

// ------------------------------------------------------------ 日志 / 提示
const LOG_TAGS = { ok: '[OK]', warn: '[WARN]', err: '[ERROR]', info: '[INFO]' };

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}

// 去掉历史消息前缀里的表情/符号，日志统一用 [级别] 前缀 + 文字颜色区分
function cleanLogMsg(msg) {
  return String(msg)
    .replace(/^[\s\u2190-\u21FF\u2300-\u27BF\u2B00-\u2BFF\u{1F000}-\u{1FAFF}\uFE0F\u25A0-\u25FF]+/u, '')
    .trim();
}

function log(msg, cls = '') {
  const el = $('log');
  const level = ['ok', 'warn', 'err'].includes(cls) ? cls : 'info';
  const now = new Date();
  const t = now.toTimeString().slice(0, 8);
  const text = cleanLogMsg(msg) || String(msg);
  const tag = LOG_TAGS[level];
  const row = document.createElement('div');
  row.className = `log-row ${level}`;
  row.setAttribute('role', 'button');
  row.tabIndex = 0;
  row.title = '点击复制';
  row.innerHTML = `<span class="log-tag">${tag}</span><span class="log-time">${t}</span>`
    + `<span class="log-msg">${escapeHtml(text)}</span>`;
  const copy = () => {
    copyText(`${tag} [${t}] ${text}`);
    toast('已复制日志', 'ok', 1500);
  };
  row.addEventListener('click', copy);
  row.addEventListener('keydown', (e) => {
    if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); copy(); }
  });
  el.appendChild(row);
  while (el.childElementCount > 300) el.removeChild(el.firstChild);
  const auto = $('log-auto');
  if (!auto || auto.checked) el.scrollTop = el.scrollHeight;
}

async function copyText(text) {
  try {
    if (navigator.clipboard && window.isSecureContext) {
      await navigator.clipboard.writeText(text);
      return;
    }
  } catch (e) { /* 回退到 execCommand */ }
  const ta = document.createElement('textarea');
  ta.value = text;
  ta.style.position = 'fixed';
  ta.style.opacity = '0';
  document.body.appendChild(ta);
  ta.select();
  try { document.execCommand('copy'); } catch (e) { /* 忽略 */ }
  ta.remove();
}

function toast(msg, type = 'info', timeout) {
  const box = $('toast-container');
  if (!box) return;
  const icon = type === 'ok' ? '✓' : type === 'warn' ? '!' : type === 'err' ? '×' : 'i';
  const el = document.createElement('div');
  el.className = `toast ${type}`;
  el.innerHTML = `<span class="toast-ico">${icon}</span><span class="toast-msg">${escapeHtml(msg)}</span>`
    + '<button class="toast-close" type="button" aria-label="关闭">×</button>';
  const close = () => {
    if (!el.isConnected) return;
    el.classList.add('hide');
    setTimeout(() => el.remove(), 150);
  };
  el.querySelector('.toast-close').addEventListener('click', (e) => {
    e.stopPropagation();
    close();
  });
  box.appendChild(el);
  while (box.childElementCount > 3) box.firstElementChild.remove();
  const ttl = timeout ?? (type === 'err' ? 5000 : 2400);
  if (ttl > 0) setTimeout(close, ttl);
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
renderer.setSize(Math.max(1, wrap.clientWidth), Math.max(1, wrap.clientHeight));
wrap.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x14181c);
scene.fog = new THREE.Fog(0x14181c, 2.2, 4.8);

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

scene.add(new THREE.HemisphereLight(0xffffff, 0x1b2028, 1.1));
const keyLight = new THREE.DirectionalLight(0xffffff, 1.4);
keyLight.position.set(0.5, -0.7, 0.95);
scene.add(keyLight);
const rimLight = new THREE.DirectionalLight(0x8fa8cc, 0.35);
rimLight.position.set(-0.6, 0.5, 0.35);
scene.add(rimLight);

// 地面网格（机器人基座坐标系 z=0 平面，1 格 = 25mm）
const grid = new THREE.GridHelper(1.0, 40, 0x2f3a4a, 0x202733);
grid.rotation.x = Math.PI / 2;
scene.add(grid);

// 基座坐标轴（X 红 / Y 绿 / Z 蓝，长度 120mm）
const axes = new THREE.AxesHelper(0.12);
scene.add(axes);

// 夹爪尖端 TCP 标记（实时位置）
const tcpMarker = new THREE.Mesh(
  new THREE.SphereGeometry(0.0065, 18, 18),
  new THREE.MeshBasicMaterial({ color: 0x4a8cff })
);
tcpMarker.position.set(0, 0.25, 0.0);
scene.add(tcpMarker);
const tcpHalo = new THREE.Mesh(
  new THREE.RingGeometry(0.009, 0.013, 32),
  new THREE.MeshBasicMaterial({ color: 0x4a8cff, side: THREE.DoubleSide, transparent: true, opacity: 0.35 })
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
      color: 0x3c6fb8, metalness: 0.2, roughness: 0.55,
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
        if (!r.ok && r.error && !/正在执行动作/.test(r.error)) log(r.error, 'warn');
      } catch (e) {
        log('点动请求失败：' + e.message, 'err');
      }
      await new Promise((res) => setTimeout(res, 60));
    }
  } finally {
    jogBusy = false;
  }
}

// ------------------------------------------------------------ 状态同步
function renderStatus(s) {
  // 顶栏：连接状态 + 运行模式（小圆点 + 文字）
  const connDot = $('conn-dot');
  const connText = $('conn-text');
  if (connDot && connText) {
    connDot.className = 'dot ' + (sseConnected ? 'ok' : 'err');
    connText.textContent = sseConnected ? '已连接' : '连接断开';
    connText.style.color = sseConnected ? '' : '#ff8f94';
  }
  let mode = '空闲';
  let modeCls = '';
  if (!sseConnected) { mode = '离线'; modeCls = 'err'; }
  else if (s) {
    if (s.estop) { mode = '已急停'; modeCls = 'err'; }
    else if (s.grasp && s.grasp.active) { mode = '抓取中'; modeCls = 'run'; }
    else if (graspDetecting) { mode = '识别中'; modeCls = 'run'; }
    else if (s.moving) { mode = '运动中'; modeCls = 'run'; }
  }
  const modeDot = $('mode-dot');
  const modeText = $('mode-text');
  if (modeDot) modeDot.className = 'dot' + (modeCls ? ' ' + modeCls : '');
  if (modeText) {
    modeText.textContent = mode;
    modeText.style.color = modeCls === 'err' ? '#ff8f94' : '';
  }

  // 异常状态标签：只显示离线/未就绪等异常
  const box = $('status-tags');
  if (!box) return;
  const tags = [];
  if (s) {
    if (!s.arm_ready) tags.push(['机械臂未就绪', s.arm_error ? 'bad' : 'warn']);
    if (!s.kin_ready) tags.push(['运动学离线', 'warn']);
    if (s.camera && !s.camera.ok) tags.push(['摄像头离线', 'warn']);
  }
  box.innerHTML = tags.map(([text, cls]) => `<span class="tag ${cls}">${escapeHtml(text)}</span>`).join('');
}

function setGraspStartLoading(active) {
  const btn = $('btn-grasp-start');
  if (!btn) return;
  btn.classList.toggle('is-loading', active);
  btn.textContent = active ? '抓取中' : '一键抓取';
}

function updateControlDisabled(s) {
  if (!s) return;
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

  // 一键抓取：未选目标时置灰但保留点击提示（不执行动作），执行/识别中才真正禁用
  const hasSelection = selectedTarget !== null && graspTargets.some((t) => t.id === selectedTarget);
  const canStart = !graspActive && !graspDetecting;
  const startBtn = $('btn-grasp-start');
  setGraspStartLoading(graspActive);
  startBtn.disabled = !canStart;
  startBtn.classList.toggle('is-grey', canStart && !hasSelection);
  startBtn.setAttribute('aria-disabled', (!canStart || !hasSelection) ? 'true' : 'false');
  $('btn-grasp-stop').disabled = !graspActive;
  $('btn-grasp-detect').disabled = graspActive || graspDetecting;
  document.querySelectorAll('.target-row:not(.empty)').forEach((b) => {
    b.disabled = graspActive || graspDetecting;
  });
}

function onState(s) {
  state = s;
  renderStatus(s);
  document.body.classList.add('ui-ready');

  // TCP 显示（顶栏）
  if (s.tcp) {
    $('tcp-hint').textContent =
      `TCP x=${s.tcp[0].toFixed(4)} y=${s.tcp[1].toFixed(4)} z=${s.tcp[2].toFixed(4)} m`;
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

  // 标定信息（面板 + 摄像头角标）
  const calibText = s.calibrated && s.calibration
    ? `已标定 ${s.calibration.n} 点 · RMSE ${Number(s.calibration.rmse_mm).toFixed(2)} mm`
    : '未标定';
  $('teach-info').textContent = `标定点 ${s.teach_count}`;
  $('calib-hud').textContent = calibText;
  $('calib-info').textContent = calibText;

  if (s.grasp) onGraspState(s.grasp);
  updateControlDisabled(s);
}

// ------------------------------------------------------------ 一键抓取
async function detectGraspTargets(showLog = true) {
  if (graspDetecting) return;
  if (state && state.grasp && state.grasp.active) {
    if (showLog) {
      log('抓取进行中，不能识别', 'warn');
      toast('抓取进行中，不能识别', 'warn');
    }
    return;
  }
  graspDetecting = true;
  graspDetectMsg = '识别中…';
  renderGraspTargets();
  if (state) {
    renderStatus(state);
    updateControlDisabled(state);
  }
  try {
    const res = await fetch('/api/grasp/detect', { method: 'POST' });
    const data = await res.json();
    if (!data.ok) throw new Error(data.error || '识别失败');
    graspTargets = data.targets || [];
    selectedTarget = null;
    graspDetectMsg = graspTargets.length ? `已识别 ${graspTargets.length} 个` : '未识别到元件';
    if (showLog) {
      if (graspTargets.length) {
        log(`识别到 ${graspTargets.length} 个元件：` + graspTargets.map((t) => `#${t.id} ${t.class_label}`).join('、'));
        toast(`已识别 ${graspTargets.length} 个元件`, 'ok');
      } else {
        log('未识别到元件', 'warn');
        toast('未识别到元件', 'warn');
      }
    }
  } catch (e) {
    graspTargets = [];
    selectedTarget = null;
    graspDetectMsg = '识别失败';
    log(`识别失败：${e.message}`, 'warn');
    toast(`识别失败：${e.message}`, 'err');
  } finally {
    graspDetecting = false;
    renderGraspTargets();
    updateGraspTargetInfo();
    if (state) {
      renderStatus(state);
      updateControlDisabled(state);
    }
  }
}

function targetTrait(t) {
  const u = Number(t.cx) / 640;
  if (!Number.isFinite(u)) return '';
  if (u < 0.36) return '左侧';
  if (u > 0.64) return '右侧';
  return '中间';
}

function setGraspStatus(text, dotCls = '') {
  const el = $('grasp-step');
  if (el) {
    el.textContent = text;
    el.title = text;
    el.classList.toggle('idle', text === '空闲');
  }
  const dot = $('grasp-dot');
  if (dot) dot.className = 'dot' + (dotCls ? ' ' + dotCls : '');
}

function renderGraspTargets() {
  const box = $('grasp-targets');
  $('grasp-detect-info').textContent = graspDetectMsg;
  if (graspDetecting) {
    // 识别中：6 行骨架与最终 6 行目标列表同尺寸
    box.innerHTML = '';
    for (let i = 0; i < 6; i++) {
      const sk = document.createElement('div');
      sk.className = 'sk sk-row-item';
      sk.setAttribute('aria-hidden', 'true');
      box.appendChild(sk);
    }
    renderCameraDetections();
    return;
  }
  const active = !!(state && state.grasp && state.grasp.active);
  box.innerHTML = '';
  for (let i = 1; i <= 6; i++) {
    const t = graspTargets.find((x) => x.id === i);
    if (!t) {
      const row = document.createElement('div');
      row.className = 'target-row empty';
      row.innerHTML = `<span class="idx">${i}</span><span class="placeholder-line"></span>`;
      box.appendChild(row);
      continue;
    }
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = 'target-row' + (selectedTarget === t.id ? ' selected' : '');
    btn.disabled = active || graspDetecting;
    btn.title = `目标 #${t.id} ${t.class_label}：(${t.x.toFixed(4)}, ${t.y.toFixed(4)}) → ${t.place_label}`;
    const trait = targetTrait(t);
    btn.innerHTML = `<span class="idx">${t.id}</span>`
      + `<span class="cls">${escapeHtml(t.class_label)}${trait ? ' · ' + trait : ''}</span>`
      + `<span class="coord">${t.x.toFixed(3)}, ${t.y.toFixed(3)}</span>`;
    btn.addEventListener('click', () => selectGraspTarget(t.id));
    box.appendChild(btn);
  }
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
  if (state) updateControlDisabled(state);
  log(`已选择目标 #${t.id} ${t.class_label}，坐标 ${t.x.toFixed(3)}, ${t.y.toFixed(3)}`);
}

function updateGraspTargetInfo() {
  const info = $('grasp-target-info');
  const t = graspTargets.find((x) => x.id === selectedTarget);
  info.textContent = t
    ? `${t.label} ${t.class_label} · ${t.x.toFixed(3)}, ${t.y.toFixed(3)} → ${t.place_label}`
    : '未选择目标';
  info.title = info.textContent;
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
  let text = '空闲';
  let dotCls = '';
  if (active) {
    text = `步骤 ${step}/${total} ${g.step_label || '准备中'}`;
    dotCls = 'run';
  } else if (g.result === 'success') {
    text = g.result_text || '抓取完成';
    dotCls = 'ok';
  } else if (g.result === 'stopped') {
    text = g.result_text || '已停止';
    dotCls = 'warn';
  } else if (g.result === 'error') {
    text = g.result_text || '抓取失败';
    dotCls = 'err';
  }
  setGraspStatus(text, dotCls);

  if (prevResult === 'running' && g.result && g.result !== 'running') {
    toast(text, g.result === 'success' ? 'ok' : g.result === 'stopped' ? 'warn' : 'err');
  }
  // 抓取成功后自动重新识别剩余元件（等待机械臂停稳）
  if (!active && g.result === 'success' && prevResult === 'running') {
    setTimeout(() => {
      if (!graspDetecting && !(state && state.grasp && state.grasp.active)) {
        detectGraspTargets(false);
      }
    }, 600);
  }
}

function connectEvents() {
  const es = new EventSource('/api/events');
  es.onopen = () => {
    if (!sseConnected) {
      sseConnected = true;
      renderStatus(state);
      toast('已重新连接', 'ok');
    }
    sseConnected = true;
  };
  es.onmessage = (ev) => {
    sseConnected = true;
    try { onState(JSON.parse(ev.data)); } catch (e) { /* ignore */ }
  };
  es.onerror = () => {
    if (sseConnected) {
      sseConnected = false;
      renderStatus(state);
    }
  };
}

// ------------------------------------------------------------ Tab 切换
function initTabs() {
  const tabBtns = document.querySelectorAll('.tab-btn');
  const panes = document.querySelectorAll('.tab-pane');
  tabBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const tab = btn.dataset.tab;
      tabBtns.forEach((b) => {
        const on = b === btn;
        b.classList.toggle('active', on);
        b.setAttribute('aria-selected', on ? 'true' : 'false');
      });
      panes.forEach((p) => p.classList.toggle('active', p.dataset.pane === tab));
    });
  });
}

// ------------------------------------------------------------ 摄像头交互
function initCamera() {
  const img = $('camera');
  const marker = $('cam-marker');
  const camWrap = $('cam-wrap');
  img.addEventListener('click', (e) => {
    const rect = img.getBoundingClientRect();
    const fx = (e.clientX - rect.left) / rect.width;
    const fy = (e.clientY - rect.top) / rect.height;
    if (fx < 0 || fx > 1 || fy < 0 || fy > 1) return;
    pickedPixel = { u: Math.round(fx * 640), v: Math.round(fy * 480) };
    marker.style.left = (fx * 100) + '%';
    marker.style.top = (fy * 100) + '%';
    marker.classList.remove('hidden');
    $('pixel-label').textContent = `像素 ${pickedPixel.u}, ${pickedPixel.v}`;
    if (state) updateControlDisabled(state);
  });
  const syncCamSkeleton = () => {
    const ready = img.naturalWidth > 0;
    camWrap.classList.toggle('cam-ready', ready);
    if (!ready) {
      $('cam-fallback').textContent = (state && state.camera && !state.camera.ok) ? '无画面' : '加载中…';
    }
  };
  img.addEventListener('load', syncCamSkeleton);
  img.addEventListener('error', syncCamSkeleton);
  setInterval(syncCamSkeleton, 300);
}

// ------------------------------------------------------------ 按钮事件
function initButtons() {
  $('btn-teach').addEventListener('click', async () => {
    if (!pickedPixel) return;
    try {
      const r = await postJSON('/api/teach_point', pickedPixel);
      if (r.ok) {
        log(`已记录标定点 #${r.count}，像素 ${pickedPixel.u}, ${pickedPixel.v}，TCP ${r.tcp.map((v) => v.toFixed(4)).join(', ')}`);
        toast(`已记录标定点 #${r.count}`, 'ok');
      } else {
        log(r.error || '记录失败', 'warn');
        toast(r.error || '记录失败', 'err');
      }
    } catch (e) {
      log('记录失败：' + e.message, 'err');
      toast('记录失败：' + e.message, 'err');
    }
  });

  $('btn-fit').addEventListener('click', async () => {
    try {
      const r = await postJSON('/api/calibrate/fit', {});
      if (r.ok) {
        log(`标定完成：${r.n} 点，RMSE ${r.rmse_mm.toFixed(2)} mm，最大误差 ${r.max_err_mm.toFixed(2)} mm`);
        $('calib-info').textContent = `已标定 ${r.n} 点 · RMSE ${r.rmse_mm.toFixed(2)} mm`;
        $('calib-hud').textContent = `已标定 ${r.n} 点 · RMSE ${r.rmse_mm.toFixed(2)} mm`;
        toast('标定完成', 'ok');
        if (!(state && state.grasp && state.grasp.active)) detectGraspTargets(true);
      } else {
        log('标定失败：' + r.error, 'err');
        toast('标定失败：' + r.error, 'err');
      }
    } catch (e) {
      log('标定失败：' + e.message, 'err');
      toast('标定失败：' + e.message, 'err');
    }
  });

  $('btn-teach-clear').addEventListener('click', async () => {
    try {
      await fetch('/api/teach_points', { method: 'DELETE' });
      pickedPixel = null;
      $('cam-marker').classList.add('hidden');
      $('pixel-label').textContent = '像素 —';
      log('已清空标定点');
      toast('已清空标定点', 'ok');
    } catch (e) {
      log('清空失败：' + e.message, 'err');
      toast('清空失败：' + e.message, 'err');
    }
  });

  $('btn-grasp-detect').addEventListener('click', () => detectGraspTargets(true));

  $('btn-grasp-start').addEventListener('click', async () => {
    if (graspDetecting) {
      toast('正在识别，请稍候', 'warn');
      return;
    }
    if (state && state.grasp && state.grasp.active) {
      toast('抓取进行中', 'warn');
      return;
    }
    if (!selectedTarget || !graspTargets.some((t) => t.id === selectedTarget)) {
      log('未选择目标', 'warn');
      toast('请先选择目标', 'warn');
      setGraspStatus('请先选择目标', 'warn');
      return;
    }
    try {
      const r = await postJSON('/api/grasp/start', { target_id: selectedTarget });
      if (!r.ok) {
        const msg = r.error || '抓取未开始';
        log(msg, 'warn');
        toast(msg, 'err');
        setGraspStatus(msg, 'err');
        return;
      }
      $('btn-grasp-stop').disabled = false;
      $('btn-grasp-start').disabled = true;
      $('btn-grasp-start').classList.remove('is-grey');
      setGraspStartLoading(true);
      setGraspStatus('准备中…', 'run');
      log(`开始抓取目标 #${r.target_id}`);
      toast('抓取已启动', 'ok', 1500);
    } catch (e) {
      log('启动抓取失败：' + e.message, 'err');
      toast('启动抓取失败：' + e.message, 'err');
    }
  });

  $('btn-grasp-stop').addEventListener('click', async () => {
    try {
      const r = await postJSON('/api/grasp/stop', {});
      if (r.ok) {
        log('停止指令已发送', 'warn');
        toast('停止指令已发送', 'warn');
      } else {
        log(r.error, 'warn');
        toast(r.error, 'warn');
      }
    } catch (e) {
      log('停止失败：' + e.message, 'err');
      toast('停止失败：' + e.message, 'err');
    }
  });

  $('btn-ik-preview').addEventListener('click', () => doIk(false));
  $('btn-ik-go').addEventListener('click', () => doIk(true));
  $('btn-home').addEventListener('click', async () => {
    try {
      const r = await postJSON('/api/home', {});
      if (r.ok) {
        log('已回初始位');
        toast('已回初始位', 'ok');
      } else {
        log(r.error || '复位失败', 'warn');
        toast(r.error || '复位失败', 'err');
      }
    } catch (e) {
      log('复位失败：' + e.message, 'err');
      toast('复位失败：' + e.message, 'err');
    }
  });

  document.querySelectorAll('.step-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      const dx = Number(btn.dataset.dx) / 1000;
      const dy = Number(btn.dataset.dy) / 1000;
      doStep(dx, dy);
    });
  });

  $('btn-estop').addEventListener('click', async () => {
    try {
      await postJSON('/api/estop', {});
      log('已急停', 'err');
      toast('已急停', 'err');
    } catch (e) {
      log('急停失败：' + e.message, 'err');
      toast('急停失败：' + e.message, 'err');
    }
  });
  $('btn-estop-clear').addEventListener('click', async () => {
    try {
      await postJSON('/api/estop/clear', {});
      log('已解除急停');
      toast('已解除急停', 'ok');
    } catch (e) {
      log('解除急停失败：' + e.message, 'err');
      toast('解除急停失败：' + e.message, 'err');
    }
  });

  $('btn-log-clear').addEventListener('click', () => {
    $('log').innerHTML = '';
    toast('日志已清空', 'ok', 1500);
  });
  $('log-auto').addEventListener('change', () => {
    const el = $('log');
    if ($('log-auto').checked) el.scrollTop = el.scrollHeight;
  });
}

async function doStep(dx, dy) {
  const hoverEl = $('hover-mm');
  const hover_mm = Math.max(0, Math.min(60, parseFloat(hoverEl ? hoverEl.value : 0) || 0));
  try {
    const r = await postJSON('/api/step', { dx, dy, hover_mm });
    if (!r.ok) {
      const msg = r.error || '步进失败';
      log(msg, 'warn');
      toast(msg, 'err');
      return;
    }
    const clipped = !!r.clipped;
    log(`步进完成：目标 (${r.target[0].toFixed(4)}, ${r.target[1].toFixed(4)})，悬停 ${hover_mm} mm，关节 [${r.joints.join(', ')}]`
      + (clipped ? '，关节超限已截断' : '') + (r.notice ? '，' + r.notice : ''), clipped || r.notice ? 'warn' : 'ok');
    if (clipped) toast('关节超限，已截断', 'warn');
    else if (r.notice) toast(r.notice, 'warn');
  } catch (e) {
    log('步进请求失败：' + e.message, 'err');
    toast('步进请求失败：' + e.message, 'err');
  }
}

async function doIk(execute) {
  const x = parseFloat($('ik-x').value);
  const y = parseFloat($('ik-y').value);
  const z = parseFloat($('ik-z').value);
  if (![x, y, z].every(Number.isFinite)) {
    log('请输入有效的 X Y Z 数值', 'warn');
    toast('请输入有效的 X Y Z 数值', 'warn');
    return;
  }
  $('ik-result').textContent = '解算中…';
  try {
    const r = await postJSON('/api/ik', { x, y, z, execute });
    if (!r.ok) {
      const msg = r.error || '解算失败';
      $('ik-result').textContent = msg;
      $('ik-result').title = msg;
      log('IK 解算失败：' + msg, 'err');
      toast('IK 解算失败：' + msg, 'err');
      return;
    }
    const js = r.joints.map((v) => v.toFixed(1)).join(', ');
    const resultText = `关节 [${js}]` + (execute ? (r.executed ? '，已执行' : '，' + (r.message || '执行失败')) : '');
    $('ik-result').textContent = resultText;
    $('ik-result').title = resultText;
    log(`${execute ? 'IK 执行' : 'IK 预览'} (${x.toFixed(3)}, ${y.toFixed(3)}, ${z}) → [${js}]`
      + (r.clipped ? '，部分关节超限已截断' : '') + (execute && !r.executed ? '，' + r.message : ''), r.clipped ? 'warn' : '');
    if (execute) {
      if (r.executed) toast('IK 已执行', 'ok');
      else toast(r.message || '执行失败', 'err');
    }
  } catch (e) {
    $('ik-result').textContent = e.message;
    $('ik-result').title = e.message;
    log('IK 请求失败：' + e.message, 'err');
    toast('IK 请求失败：' + e.message, 'err');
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

function fitStage() {
  const stage = $('viewport');
  const frame = $('cam-frame');
  if (!stage || !frame) return;
  const pad = 12;
  const availW = Math.max(200, stage.clientWidth - pad * 2);
  const availH = Math.max(150, stage.clientHeight - pad * 2);
  let w = availW;
  let h = w * 3 / 4;
  if (h > availH) {
    h = availH;
    w = h * 4 / 3;
  }
  frame.style.width = `${Math.round(w)}px`;
  frame.style.height = `${Math.round(h)}px`;
}

function onResize() {
  fitStage();
  const w = Math.max(1, wrap.clientWidth);
  const h = Math.max(1, wrap.clientHeight);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
  renderer.setSize(w, h);
}

// ------------------------------------------------------------ 3D 辅助悬浮小窗
function initTwinPanel() {
  const panel = $('twin-panel');
  const stage = $('viewport');
  const head = $('twin-head');
  const toggle = $('btn-twin-toggle');
  if (!panel || !stage || !head || !toggle) return;

  const clampPanel = () => {
    if (!panel.style.left) return;
    const sr = stage.getBoundingClientRect();
    const pr = panel.getBoundingClientRect();
    const maxX = Math.max(4, sr.width - pr.width - 4);
    const maxY = Math.max(4, sr.height - pr.height - 4);
    const x = Math.max(4, Math.min(maxX, parseFloat(panel.style.left) || 4));
    const y = Math.max(4, Math.min(maxY, parseFloat(panel.style.top) || 4));
    panel.style.left = `${x}px`;
    panel.style.top = `${y}px`;
  };

  let drag = null;
  head.addEventListener('pointerdown', (e) => {
    if (e.target.closest('button')) return;
    const pr = panel.getBoundingClientRect();
    const sr = stage.getBoundingClientRect();
    drag = { dx: e.clientX - pr.left, dy: e.clientY - pr.top };
    panel.style.right = 'auto';
    panel.style.bottom = 'auto';
    panel.style.left = `${pr.left - sr.left}px`;
    panel.style.top = `${pr.top - sr.top}px`;
    try { head.setPointerCapture(e.pointerId); } catch (err) { /* 忽略 */ }
    e.preventDefault();
  });
  head.addEventListener('pointermove', (e) => {
    if (!drag) return;
    const sr = stage.getBoundingClientRect();
    const w = panel.offsetWidth;
    const h = panel.offsetHeight;
    let x = e.clientX - sr.left - drag.dx;
    let y = e.clientY - sr.top - drag.dy;
    x = Math.max(4, Math.min(sr.width - w - 4, x));
    y = Math.max(4, Math.min(sr.height - h - 4, y));
    panel.style.left = `${x}px`;
    panel.style.top = `${y}px`;
  });
  const endDrag = (e) => {
    if (!drag) return;
    drag = null;
    try { head.releasePointerCapture(e.pointerId); } catch (err) { /* 忽略 */ }
  };
  head.addEventListener('pointerup', endDrag);
  head.addEventListener('pointercancel', endDrag);

  toggle.addEventListener('click', () => {
    const collapsed = panel.classList.toggle('collapsed');
    toggle.textContent = collapsed ? '展开' : '收起';
    clampPanel();
    requestAnimationFrame(() => { if (!collapsed) onResize(); });
  });
  window.addEventListener('resize', clampPanel);
}

// ------------------------------------------------------------ 日志高度拖动
function initLogResizer() {
  const handle = $('log-resizer');
  const panel = document.querySelector('.panel');
  const scroll = $('panel-scroll');
  const logSec = $('log-section');
  if (!handle || !panel || !scroll || !logSec) return;

  let dragging = false;
  let startY = 0;
  let startH = 0;
  const move = (e) => {
    if (!dragging) return;
    const rect = panel.getBoundingClientRect();
    const maxH = Math.max(110, rect.height - 180);
    const h = Math.max(110, Math.min(maxH, startH + (startY - e.clientY)));
    logSec.style.flex = `0 0 ${Math.round(h)}px`;
    scroll.style.flex = '1 1 0';
  };
  const up = () => {
    if (!dragging) return;
    dragging = false;
    document.body.style.userSelect = '';
    window.removeEventListener('pointermove', move);
    window.removeEventListener('pointerup', up);
  };
  handle.addEventListener('pointerdown', (e) => {
    dragging = true;
    startY = e.clientY;
    startH = logSec.getBoundingClientRect().height;
    document.body.style.userSelect = 'none';
    window.addEventListener('pointermove', move);
    window.addEventListener('pointerup', up);
    e.preventDefault();
  });
  handle.addEventListener('dblclick', () => {
    logSec.style.flex = '';
    scroll.style.flex = '';
  });
}

// ------------------------------------------------------------ 入口
async function main() {
  initTabs();
  initTwinPanel();
  initLogResizer();
  buildSliders();
  initCamera();
  initButtons();
  renderGraspTargets();
  updateGraspTargetInfo();
  setGraspStatus('空闲', '');
  onResize();
  setTimeout(() => detectGraspTargets(false), 400);
  window.addEventListener('resize', onResize);
  connectEvents();
  animate();
  // 3D 模型加载（完成后立即隐藏加载提示）
  try {
    const n = await buildRobot();
    $('robot-loading').style.display = 'none';
    log(`模型已加载：${n} 个网格`);
  } catch (e) {
    $('robot-loading').textContent = '模型加载失败';
    log('模型加载失败：' + e.message, 'err');
    toast('模型加载失败：' + e.message, 'err');
  }
}

main();
