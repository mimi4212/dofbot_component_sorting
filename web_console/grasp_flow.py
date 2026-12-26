"""一键自动抓取任务流（基于摄像头识别当前元件摆放）

复用现有资源，不重复造轮子：
- 目标识别复用主程序 ComponentIdentify（YOLOv5s OM + config/calibration.json 单应标定），
  由 vision.py 对最新摄像头帧做检测，得到每个元件当前的类别、像素尺寸与世界坐标；
- 运动复用 ArmService.move_to（串口单工作线程队列），停止复用 ArmService.stop_motion；
- IK 复用 ROS2 /dofbot/kinemarics，正/逆运动学补偿复用 robot.fk_tip / lift_tip；
- 抓取参数（预张角、闭合角、高度补偿、空夹判定）、向里微调、闭环补差与六类放料位
  与主程序 main.py 保持一致。
"""

import math
import os
import threading
import time

from robot import fk_tip, lift_tip, read_xyt

TARGET_COUNT = 6
APPROACH_HEIGHT_M = 0.06          # 目标正上方悬停高度 60mm
APPROACH_BLEND = 0.8              # 悬停解算失败时退回主程序的 80% 过渡位
GRIPPER_OPEN = 30                 # 夹爪全开
GRIPPER_CLOSE_MAX = 155           # 与 main.py 开关/电容闭合角一致

# 主程序六类元件标签（中文名）
CLASS_LABELS = {
    "battery": "电池",
    "capacitor": "电容",
    "cement_resistor": "水泥电阻",
    "relay": "继电器",
    "switch1": "开关1",
    "switch2": "开关2",
}

# 与 main.py GRIPPER_CONFIG 一致的抓取参数（预张角 / 闭合角 / 高度补偿 / 空夹判定）
GRIPPER_CONFIG = {
    "battery": {"pregrasp_open": 30, "close_angle": 130, "grasp_drop_mm": 2},
    "capacitor": {"pregrasp_open": 98, "close_angle": 155, "grasp_drop_mm": -12, "empty_check": True},
    "cement_resistor": {"pregrasp_open": 30, "close_angle": 143, "grasp_drop_mm": 2},
    "relay": {"pregrasp_open": 30, "close_angle": 152, "grasp_drop_mm": 2},
    "switch1": {"pregrasp_open": 110, "close_angle": 155, "grasp_drop_mm": -15, "empty_check": True},
    "switch2": {"pregrasp_open": 110, "close_angle": 155, "grasp_drop_mm": -6, "empty_check": True},
    "default": {"pregrasp_open": 30, "close_angle": 140, "grasp_drop_mm": 2},
}

# 与 main.py PLACE_POSITIONS 一致的六类放料位（仅 j1~j5，夹爪角度由流程控制）
PLACE_POSITIONS = {
    "battery": [135, 43, 50, 41, 90],
    "capacitor": [150, 58, 35, 30, 90],
    "cement_resistor": [170, 65, 28, 23, 90],
    "relay": [10, 65, 28, 23, 90],
    "switch1": [30, 58, 35, 30, 90],
    "switch2": [45, 43, 50, 41, 90],
}

# 步骤：复位 → 目标上方 → 下降 → 闭合抓取 → 上升 → 放置位 → 松开
STEP_LABELS = {
    1: "复位",
    2: "移动到目标上方",
    3: "下降到抓取位",
    4: "夹爪闭合抓取",
    5: "上升到安全高度",
    6: "返回放置位",
    7: "张开夹爪放置",
}
STEP_TOTAL = len(STEP_LABELS)
MOVE_TIME_MS = {
    1: 2500,
    2: 2500,
    3: 1200,
    4: 1200,
    5: 1500,
    6: 2500,
    7: 1000,
}

# 抓取点径向微调（毫米，正=朝机械臂方向/向里平移），与 main.py 保持一致，支持环境变量现场试参
GRASP_TRIM_MM = float(os.environ.get("DOFBOT_GRASP_TRIM_MM", "8"))
_DROP_ENV = os.environ.get("DOFBOT_GRASP_DROP_MM")
GRASP_DROP_MM = float(_DROP_ENV) if _DROP_ENV not in (None, "") else None
CLOSED_LOOP_ENABLED = True
CLOSED_LOOP_TOL_MM = 2.5
CLOSED_LOOP_MAX_ITER = 3


class GraspError(Exception):
    """抓取流程执行失败"""


class GraspCancelled(Exception):
    """抓取流程被用户停止"""


def _clamp_servo5(joints5):
    out = []
    for v in joints5[:5]:
        try:
            v = float(v)
        except (TypeError, ValueError):
            v = 90.0
        out.append(max(0.0, min(180.0, v)))
    return out


def _blend_joints5(a, b, s):
    """5 个关节从 a 线性插值到 b 的 s 处"""
    return [int(round(float(a[i]) + (float(b[i]) - float(a[i])) * s)) for i in range(5)]


def apply_grasp_trim(x, y, trim_mm):
    """把抓取目标点沿“指向机械臂基座原点”的径向平移 trim_mm（正=向里/朝机械臂）"""
    if abs(trim_mm) < 0.01:
        return x, y
    r = math.hypot(x, y)
    if r < 1e-6:
        return x, y
    return x - x / r * trim_mm / 1000.0, y - y / r * trim_mm / 1000.0


def get_grasp_params(cls_name):
    """返回 (预张角, 闭合角, 高度补偿mm, 是否空夹判定)，环境变量覆盖规则与 main.py 一致"""
    cfg = GRIPPER_CONFIG.get(cls_name, GRIPPER_CONFIG["default"])
    pregrasp = int(cfg.get("pregrasp_open", GRIPPER_OPEN))
    drop_mm = GRASP_DROP_MM if GRASP_DROP_MM is not None else float(cfg.get("grasp_drop_mm", 2.0))
    close_angle = int(cfg.get("close_angle", 140))
    if cls_name in ("switch1", "switch2"):
        if os.environ.get("DOFBOT_SWITCH_PREOPEN"):
            pregrasp = int(float(os.environ["DOFBOT_SWITCH_PREOPEN"]))
        if os.environ.get("DOFBOT_SWITCH_DROP_MM"):
            drop_mm = float(os.environ["DOFBOT_SWITCH_DROP_MM"])
    if os.environ.get("DOFBOT_TUNE", "").strip() == cls_name:
        if os.environ.get("DOFBOT_TUNE_PREOPEN"):
            pregrasp = int(float(os.environ["DOFBOT_TUNE_PREOPEN"]))
        if os.environ.get("DOFBOT_TUNE_DROP"):
            drop_mm = float(os.environ["DOFBOT_TUNE_DROP"])
        if os.environ.get("DOFBOT_TUNE_CLOSE"):
            close_angle = int(float(os.environ["DOFBOT_TUNE_CLOSE"]))
    pregrasp = max(0, min(180, pregrasp))
    close_angle = max(GRIPPER_OPEN, min(GRIPPER_CLOSE_MAX, close_angle))
    return pregrasp, close_angle, drop_mm, bool(cfg.get("empty_check"))


class AutoGraspManager:
    """一键抓取任务管理：保存识别结果、校验、启动、停止、状态与日志事件（供 SSE / 接口读取）"""

    def __init__(self, arm, kin):
        self.arm = arm
        self.kin = kin
        self._lock = threading.RLock()
        self._thread = None
        self._cancel = None
        self.run_id = 0
        self._seq = 0
        self._events = []
        self._detections = []
        self._state = {
            "active": False,
            "run_id": 0,
            "target_id": None,
            "target_label": "",
            "step": 0,
            "step_total": STEP_TOTAL,
            "step_label": "空闲",
            "message": "",
            "result": None,       # None | running | success | stopped | error
            "result_text": "",
            "started_at": None,
            "finished_at": None,
            "detect_ts": None,
            "detect_count": 0,
        }

    # ---------- 查询 ----------
    def targets(self):
        with self._lock:
            return [dict(t) for t in self._detections]

    def is_active(self):
        with self._lock:
            return bool(self._state["active"])

    def public_state(self):
        with self._lock:
            data = dict(self._state)
            data["events"] = list(self._events[-80:])
            data["running"] = bool(self._thread is not None and self._thread.is_alive())
            return data

    # ---------- 识别结果 ----------
    def set_detections(self, targets, ts=None, error=""):
        with self._lock:
            self._detections = [dict(t) for t in (targets or [])][:TARGET_COUNT]
            self._state["detect_ts"] = None if ts is None else round(float(ts), 2)
            self._state["detect_count"] = len(self._detections)
        if error:
            print("[一键抓取] 识别失败：%s" % error)

    # ---------- 日志/状态 ----------
    def _emit(self, target_id, msg, level=""):
        with self._lock:
            self._seq += 1
            now = time.time()
            entry = {
                "seq": self._seq,
                "ts": round(now, 2),
                "time": time.strftime("%H:%M:%S", time.localtime(now)),
                "target_id": target_id,
                "msg": msg,
                "level": level,
            }
            self._events.append(entry)
            if len(self._events) > 200:
                self._events = self._events[-120:]
            self._state["message"] = msg
        print("[一键抓取%s] %s" % ("" if target_id is None else " #%s" % target_id, msg))

    def _set_step(self, step, label):
        with self._lock:
            self._state["step"] = step
            self._state["step_label"] = label

    # ---------- 启动 / 停止 ----------
    def start(self, target_id):
        try:
            tid = int(target_id)
        except (TypeError, ValueError):
            return False, "请先选择要抓取的目标（1–6）", None
        if not 1 <= tid <= TARGET_COUNT:
            return False, "目标编号无效，请选择 1–6", None

        with self._lock:
            if self._state["active"]:
                return False, "已有抓取任务正在执行，请先停止或等待完成", tid
            if self.arm.estop:
                return False, "已急停，请先解除急停", tid
            if self.arm.arm is None:
                return False, "机械臂未就绪：" + (self.arm.error or "初始化中"), tid
            if self.arm.moving or self.arm._jobs:
                return False, "机械臂正在执行动作，请稍候", tid
            if not self._detections:
                return False, "尚未识别到元件，请先点击「刷新识别」检测当前摆放", tid
            target = next((dict(t) for t in self._detections if int(t.get("id", -1)) == tid), None)
            if target is None:
                return False, "目标 #%d 不在当前识别结果中，请刷新识别后重新选择" % tid, tid
            if target.get("class") not in PLACE_POSITIONS:
                return False, "暂不支持该元件类型：%s" % target.get("class"), tid

            self.run_id += 1
            run_id = self.run_id
            cancel = threading.Event()
            self._cancel = cancel
            self._seq = 0
            self._events = []
            self._state.update({
                "active": True,
                "run_id": run_id,
                "target_id": tid,
                "target_label": "%s（%s）" % (target.get("label", "目标"), target.get("class_label", "")),
                "step": 0,
                "step_total": STEP_TOTAL,
                "step_label": "准备中",
                "message": "准备开始",
                "result": "running",
                "result_text": "",
                "started_at": time.time(),
                "finished_at": None,
            })

        self._emit(
            tid,
            "开始一键抓取：%s，世界坐标 (%.4f, %.4f) → %s"
            % (target.get("class_label", target.get("class")), target["x"], target["y"], target["place_label"]),
        )
        payload = {
            "id": tid,
            "class": target["class"],
            "class_label": target.get("class_label", target["class"]),
            "x": float(target["x"]),
            "y": float(target["y"]),
            "place_label": target.get("place_label", ""),
        }
        self._thread = threading.Thread(
            target=self._run,
            args=(payload, cancel),
            name="auto-grasp",
            daemon=True,
        )
        self._thread.start()
        return True, "", tid

    def stop(self):
        with self._lock:
            if not self._state["active"] or self._cancel is None:
                return False, "当前没有进行中的抓取任务"
            self._state["message"] = "正在停止…"
            cancel = self._cancel
        cancel.set()
        self.arm.stop_motion()
        return True, ""

    # ---------- 动作辅助 ----------
    def _compute_pose(self, target, home5):
        """由识别到的世界坐标解算抓取关节：径向微调 → IK → 高度补偿 → 正上方悬停位"""
        tid = target["id"]
        cls = target["class"]
        pregrasp, close_angle, drop_mm, empty_check = get_grasp_params(cls)
        x, y = float(target["x"]), float(target["y"])
        tx, ty = apply_grasp_trim(x, y, GRASP_TRIM_MM)
        try:
            ik5 = self.kin.ik(tx, ty)
        except Exception as e:  # noqa: BLE001
            raise GraspError("运动学 IK 解算失败：%s" % e)
        if not isinstance(ik5, (list, tuple)) or len(ik5) < 5:
            raise GraspError("运动学 IK 返回无效")
        base5 = [float(v) for v in ik5[:5]]
        if any(v < 0 or v > 180 for v in base5):
            raise GraspError(
                "IK 关节超出范围（%s），目标可能靠近工作区边缘" % ", ".join("%.1f" % v for v in base5)
            )
        if abs(drop_mm) > 0.01:
            lowered = lift_tip(base5, -drop_mm / 1000.0)
            if lowered is not None:
                base5 = _clamp_servo5(lowered)
            else:
                self._emit(tid, "⚠ 高度补偿求解失败，使用 IK 原始关节", "warn")
        lifted = lift_tip(base5, APPROACH_HEIGHT_M)
        if lifted is not None:
            approach5 = _clamp_servo5(lifted)
        else:
            approach5 = _blend_joints5(home5, base5, APPROACH_BLEND)
            self._emit(tid, "⚠ 正上方悬停位解算失败，退回 80% 过渡位", "warn")
        self._emit(
            tid,
            "定位：向里微调 %.0fmm 后 (%.4f, %.4f) → 预张 %d° / 闭合 %d°，高度补偿 %+.0fmm"
            % (GRASP_TRIM_MM, tx, ty, pregrasp, close_angle, drop_mm),
        )
        return {
            "base5": base5,
            "approach5": approach5,
            "pregrasp": pregrasp,
            "close_angle": close_angle,
            "empty_check": empty_check,
        }

    def _move_step(self, step, target_id, joints6, cancel, time_ms=None, log_step=True):
        label = STEP_LABELS[step]
        if cancel.is_set():
            raise GraspCancelled()
        if log_step:
            self._set_step(step, label)
            self._emit(target_id, "步骤 %d/%d：%s" % (step, STEP_TOTAL, label))
        ev = threading.Event()
        ms = int(time_ms if time_ms is not None else MOVE_TIME_MS.get(step, 1500))
        ok, msg = self.arm.move_to(
            joints6,
            ms,
            "一键抓取 #%d %s" % (target_id, label),
            event=ev,
        )
        if not ok:
            raise GraspError(msg or "运动指令被拒绝")
        while not ev.wait(0.05):
            if cancel.is_set():
                raise GraspCancelled()
        if cancel.is_set():
            raise GraspCancelled()

    def _move_accurate(self, step, target_id, target5, gripper, time_ms, cancel):
        """关节闭环移动（与 main.py move_to_joints_accurate 相同思路）：
        先按 IK 关节下发，再读回实际角度用 FK 计算指尖误差，必要时在关节空间补差。"""
        target5 = _clamp_servo5(target5)
        goal = fk_tip(target5)
        cmd = [int(round(v)) for v in target5]
        actual = None
        for it in range(CLOSED_LOOP_MAX_ITER + 1):
            if it == 0:
                self._move_step(step, target_id, [float(v) for v in cmd] + [gripper], cancel, time_ms=time_ms)
            else:
                self._emit(
                    target_id,
                    "闭环修正#%d：实际角 %s，补差 %s"
                    % (
                        it,
                        [int(round(v)) for v in actual],
                        [round(target5[k] - actual[k], 1) for k in range(5)],
                    ),
                )
                self._move_step(
                    step, target_id, [float(v) for v in cmd] + [gripper], cancel,
                    time_ms=time_ms, log_step=False,
                )
            if not CLOSED_LOOP_ENABLED:
                return
            actual = self.arm.read_actual5()
            if actual is None:
                return
            tip = fk_tip(actual)
            err_mm = math.sqrt(sum((goal[k] - tip[k]) ** 2 for k in range(3))) * 1000.0
            if err_mm <= CLOSED_LOOP_TOL_MM or it == CLOSED_LOOP_MAX_ITER:
                self._emit(target_id, "闭环到位（%s）：指尖误差 %.1fmm" % (STEP_LABELS.get(step, ""), err_mm))
                return
            cmd = [
                int(round(max(0.0, min(180.0, cmd[k] + (target5[k] - actual[k])))))
                for k in range(5)
            ]

    # ---------- 主流程 ----------
    def _run(self, target, cancel):
        tid = target["id"]
        step = 0
        try:
            home6 = list(read_xyt()[0])
            if len(home6) < 6:
                home6 = (home6 + [GRIPPER_OPEN] * 6)[:6]
            home6 = home6[:6]
            home5 = _clamp_servo5(home6[:5])

            pose = self._compute_pose(target, home5)
            base5 = pose["base5"]
            approach5 = pose["approach5"]
            pregrasp = pose["pregrasp"]
            close_angle = pose["close_angle"]
            empty_check = pose["empty_check"]
            place5 = _clamp_servo5(PLACE_POSITIONS[target["class"]])

            # 1 复位
            step = 1
            self._move_step(step, tid, home6, cancel)
            # 2 移动到目标正上方（夹爪预张）
            step = 2
            self._move_step(step, tid, approach5 + [pregrasp], cancel)
            # 3 下降到抓取位（闭环修正指尖位置）
            step = 3
            self._move_accurate(step, tid, base5, pregrasp, MOVE_TIME_MS[3], cancel)
            # 4 夹爪闭合抓取
            step = 4
            self._move_step(step, tid, base5 + [close_angle], cancel)
            g_close = self.arm.read_gripper()
            if g_close is not None:
                self._emit(
                    tid,
                    "夹爪闭合：指令 %d°，读回 %.0f°%s"
                    % (
                        close_angle,
                        g_close,
                        "（被元件挡住，已夹到）" if g_close < close_angle - 3 else "（接近闭合到底，抬起后确认）",
                    ),
                )
            # 5 上升到安全高度
            step = 5
            self._move_step(step, tid, approach5 + [close_angle], cancel)
            g_lift = self.arm.read_gripper()
            if g_lift is not None:
                if g_close is not None and g_lift - g_close >= 5:
                    raise GraspError(
                        "抬起后夹爪明显变松（闭合读回 %.0f° → 抬起读回 %.0f°），元件可能滑脱"
                        % (g_close, g_lift)
                    )
                if empty_check and g_lift >= close_angle - 2:
                    raise GraspError(
                        "抬起后夹爪接近闭合到底（读回 %.0f°，指令 %d°），可能未夹到元件"
                        % (g_lift, close_angle)
                    )
                self._emit(tid, "抬起检查：夹爪读回 %.0f° → 已夹住元件" % g_lift)
            # 6 返回对应放料位（闭环修正）
            step = 6
            self._move_accurate(step, tid, place5, close_angle, MOVE_TIME_MS[6], cancel)
            # 7 张开夹爪放置
            step = 7
            self._move_step(step, tid, place5 + [GRIPPER_OPEN], cancel)

            result_text = "目标 #%d（%s）抓取并放置到%s完成" % (
                tid, target["class_label"], target["place_label"])
            with self._lock:
                self._state.update({
                    "active": False,
                    "step": STEP_TOTAL,
                    "step_label": "已完成",
                    "result": "success",
                    "result_text": result_text,
                    "message": result_text,
                    "finished_at": time.time(),
                })
            self._emit(tid, "✅ " + result_text, "ok")
        except GraspCancelled:
            result_text = "已停止：目标 #%d 在步骤 %d/%d（%s）被中断" % (
                tid, step, STEP_TOTAL, STEP_LABELS.get(step, "-"))
            with self._lock:
                self._state.update({
                    "active": False,
                    "step": step,
                    "step_label": "已停止",
                    "result": "stopped",
                    "result_text": result_text,
                    "message": result_text,
                    "finished_at": time.time(),
                })
            self._emit(tid, "⏹ " + result_text, "warn")
        except GraspError as e:
            result_text = "抓取失败：目标 #%d 步骤 %d/%d（%s）%s" % (
                tid, step, STEP_TOTAL, STEP_LABELS.get(step, "-"), str(e))
            with self._lock:
                self._state.update({
                    "active": False,
                    "step": step,
                    "step_label": "执行失败",
                    "result": "error",
                    "result_text": result_text,
                    "message": result_text,
                    "finished_at": time.time(),
                })
            self._emit(tid, "❌ " + result_text, "err")
        except Exception as e:  # noqa: BLE001
            result_text = "抓取异常：目标 #%d 步骤 %d/%d：%s" % (
                tid, step, STEP_TOTAL, STEP_LABELS.get(step, "-"), str(e))
            with self._lock:
                self._state.update({
                    "active": False,
                    "step": step,
                    "step_label": "执行异常",
                    "result": "error",
                    "result_text": result_text,
                    "message": result_text,
                    "finished_at": time.time(),
                })
            self._emit(tid, "❌ " + result_text, "err")
        finally:
            # 仅清理属于当前线程的引用，避免上一个任务的收尾覆盖刚启动的新任务
            with self._lock:
                if self._thread is threading.current_thread():
                    self._cancel = None
                    self._thread = None
