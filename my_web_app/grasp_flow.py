# coding: utf-8
"""一键自动抓取任务流

复用现有资源，不重复造轮子：
- 目标 1~6 的抓取点位来自现有标定系统 config/teach_points.json 的前 6 条记录
  （每条已包含舵机实际关节角度 joints 与 TCP 坐标 tcp）；
- 运动全部复用 ArmService.move_to（串口单工作线程队列），停止复用 ArmService.stop_motion；
- 放置位复用主程序 main.py 的六类放料位 PLACE_POSITIONS（按目标编号 1~6 对应）。
"""

import threading
import time

from robot import lift_tip, read_xyt

TARGET_COUNT = 6
APPROACH_HEIGHT_M = 0.06          # 目标上方悬停高度 60mm
GRIPPER_OPEN = 30                 # 夹爪全开
GRIPPER_CLOSE = 150               # 夹爪闭合

# 目标编号 1~6 与六类元件的对应关系（同时对应主程序六类放料位）
TARGET_CLASSES = [
    "battery",
    "capacitor",
    "cement_resistor",
    "relay",
    "switch1",
    "switch2",
]
CLASS_LABELS = {
    "battery": "电池",
    "capacitor": "电容",
    "cement_resistor": "水泥电阻",
    "relay": "继电器",
    "switch1": "开关1",
    "switch2": "开关2",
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

# 步骤：复位如下，其余动作时间沿用主程序经验值（毫秒）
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
    2: 2200,
    3: 1400,
    4: 1000,
    5: 1400,
    6: 2500,
    7: 1000,
}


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


def build_targets(points):
    """把 teach_points 前 6 条映射为目标 1~6；不足 6 条时保留入口但标记不可用"""
    points = points if isinstance(points, list) else []
    targets = []
    for idx in range(TARGET_COUNT):
        cls = TARGET_CLASSES[idx]
        item = {
            "id": idx + 1,
            "label": "目标 %d" % (idx + 1),
            "available": False,
            "tcp": None,
            "place_class": cls,
            "place_label": CLASS_LABELS.get(cls, cls) + "放料位",
            "point_index": idx + 1,
        }
        if idx < len(points) and isinstance(points[idx], dict):
            p = points[idx]
            joints = p.get("joints") or p.get("cmd_joints")
            tcp = p.get("tcp") or p.get("cmd_tcp")
            if isinstance(joints, (list, tuple)) and len(joints) >= 5 and isinstance(tcp, (list, tuple)) and len(tcp) >= 3:
                item["available"] = True
                item["tcp"] = [round(float(v), 4) for v in tcp[:3]]
                item["_joints5"] = _clamp_servo5(joints)
        targets.append(item)
    return targets


class AutoGraspManager:
    """一键抓取任务管理：校验、启动、停止、状态与日志事件（供 SSE / 接口读取）"""

    def __init__(self, arm, kin, load_points):
        self.arm = arm
        self.kin = kin
        self._load_points = load_points
        self._lock = threading.RLock()
        self._thread = None
        self._cancel = None
        self.run_id = 0
        self._seq = 0
        self._events = []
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
        }

    # ---------- 查询 ----------
    def targets(self):
        return build_targets(self._load_points())

    def public_state(self):
        with self._lock:
            data = dict(self._state)
            data["events"] = list(self._events[-80:])
            data["running"] = bool(self._thread is not None and self._thread.is_alive())
            return data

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
            return False, "请先选择目标（1–6）", None
        if not 1 <= tid <= TARGET_COUNT:
            return False, "目标编号无效，请选择 1–6", None

        targets = self.targets()
        target = targets[tid - 1]
        if not target["available"]:
            return False, "目标 #%d 尚无标定点，请先在标定面板完成标定" % tid, tid

        with self._lock:
            if self._state["active"]:
                return False, "已有抓取任务正在执行，请先停止或等待完成", tid
            if self.arm.estop:
                return False, "已急停，请先解除急停", tid
            if self.arm.arm is None:
                return False, "机械臂未就绪：" + (self.arm.error or "初始化中"), tid
            if self.arm.moving or self.arm._jobs:
                return False, "机械臂正在执行动作，请稍候", tid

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
                "target_label": target["label"],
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
            "开始一键抓取：%s → %s（标定点 #%d）" % (target["label"], target["place_label"], tid),
        )
        target_payload = {
            "id": tid,
            "label": target["label"],
            "joints5": list(target["_joints5"]),
            "tcp": target["tcp"],
            "place_class": target["place_class"],
            "place_label": target["place_label"],
        }
        self._thread = threading.Thread(
            target=self._run,
            args=(target_payload, cancel),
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
    def _approach_joints(self, target):
        """求目标正上方 60mm 的关节角：优先 lift_tip，失败退回 IK(x,y,z+60mm)"""
        target5 = _clamp_servo5(target["joints5"])
        lifted = lift_tip(target5, APPROACH_HEIGHT_M)
        if lifted is not None:
            return _clamp_servo5(lifted)
        tcp = target["tcp"]
        try:
            lifted = self.kin.ik(tcp[0], tcp[1], tcp[2] + APPROACH_HEIGHT_M)
            return _clamp_servo5(lifted)
        except Exception:  # noqa: BLE001
            # 抬升解算失败时退回目标位（仍可抓取，仅缺少上方过渡）
            self._emit(target["id"], "⚠ 目标上方悬停位解算失败，直接从复位位移动至抓取位", "warn")
            return target5

    def _move_step(self, step, target_id, joints6, cancel):
        label = STEP_LABELS[step]
        if cancel.is_set():
            raise GraspCancelled()
        self._set_step(step, label)
        self._emit(target_id, "步骤 %d/%d：%s" % (step, STEP_TOTAL, label))
        ev = threading.Event()
        ok, msg = self.arm.move_to(
            joints6,
            MOVE_TIME_MS.get(step, 1500),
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

    # ---------- 主流程 ----------
    def _run(self, target, cancel):
        tid = target["id"]
        step = 0
        try:
            home6 = read_xyt()[0]
            target5 = _clamp_servo5(target["joints5"])
            place5 = _clamp_servo5(PLACE_POSITIONS[target["place_class"]])
            approach5 = self._approach_joints(target)

            # 1 复位
            step = 1
            self._move_step(step, tid, list(home6), cancel)
            # 2 移动到目标上方（夹爪张开）
            step = 2
            self._move_step(step, tid, approach5 + [GRIPPER_OPEN], cancel)
            # 3 下降到目标抓取位
            step = 3
            self._move_step(step, tid, target5 + [GRIPPER_OPEN], cancel)
            # 4 夹爪闭合抓取
            step = 4
            self._move_step(step, tid, target5 + [GRIPPER_CLOSE], cancel)
            self._emit(tid, "夹爪已闭合（指令 %d°），开始抬起" % GRIPPER_CLOSE)
            # 5 上升到安全高度
            step = 5
            self._move_step(step, tid, approach5 + [GRIPPER_CLOSE], cancel)
            # 6 返回对应放料位
            step = 6
            self._move_step(step, tid, place5 + [GRIPPER_CLOSE], cancel)
            # 7 张开夹爪放置
            step = 7
            self._move_step(step, tid, place5 + [GRIPPER_OPEN], cancel)

            result_text = "目标 #%d 抓取并放置到 %s（%s）完成" % (
                tid, target["place_label"], target["place_class"])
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
