# coding: utf-8
"""DOFBOT 机械臂网页控制台核心逻辑

包含：
1. ArmService  —— 封装 Arm_Lib 串口舵机控制（单工作线程串行执行动作，支持急停/点动合并）
2. Kinematics  —— 调用 ROS2 服务 /dofbot/kinemarics 做逆运动学（IK）解算
3. fk_tip      —— 本地正运动学：舵机角度 → 夹爪尖端 TCP 坐标（米）
                  关节参数与 dofbot_moveit/urdf/dofbot.urdf 一致，已用 IK 输出样本校验：
                  IK 反解出的关节角经本 FK 计算后，TCP 落在 IK 目标 (x, y, 0) 上（误差 < 1.5mm）
4. 标定点读写与单应矩阵拟合（像素 ↔ 世界坐标）
"""

import os
import json
import math
import time
import collections
import threading
from time import sleep

ROS2_ROOT = os.environ.get(
    "DOFBOT_ROS2_ROOT",
    "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm",
)
PROJECT_ROOT = os.environ.get(
    "DOFBOT_PROJECT_ROOT",
    os.path.join(ROS2_ROOT, "dofbot_component_sorting"),
)
CONFIG_DIR = os.path.join(PROJECT_ROOT, "config")
XYT_PATH = os.path.join(CONFIG_DIR, "XYT_config.txt")
TEACH_PATH = os.path.join(CONFIG_DIR, "teach_points.json")
CALIB_PATH = os.path.join(CONFIG_DIR, "calibration.json")

# 舵机角度范围（度）
JOINT_LIMITS = [(0, 180)] * 5
GRIPPER_LIMITS = (30, 155)   # 30 = 全开，150 ≈ 全闭；自动抓取按元件类别最高 155（与 main.py 实测参数一致）
DEFAULT_JOINTS = [92, 130, 0, 0, 90, 30]

# 夹爪长度（米），与 dofbot_server.cpp 中 tool_param 一致
TOOL_LEN = 0.12
JOG_TIME_MS = 250
MOVE_TIME_MS = 2500

# 与 dofbot.urdf 一致的关节链：(origin xyz, origin rpy)，旋转轴均为 z
JOINT_DEFS = (
    ((0.0, 0.0, 0.064), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0435), (0.0, 1.5708, 0.0)),
    ((-0.08285, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.08285, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.07385, -0.00215, 0.0), (0.0, -1.5708, 0.0)),
)


# ---------------------------------------------------------------- 4x4 矩阵工具
def _mat_mul(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _trans(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]]


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]]


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def _rpy(r, p, y):
    # URDF 固定轴 rpy：R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return _mat_mul(_rot_z(y), _mat_mul(_rot_y(p), _rot_x(r)))


def fk_tip(servo_joints5):
    """输入舵机角度 [j1..j5]（度，90 为 URDF 零位），返回夹爪尖端 TCP 在基座坐标系下的 (x, y, z)，单位米"""
    m = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    for i in range(5):
        xyz, rpy = JOINT_DEFS[i]
        q = math.radians(float(servo_joints5[i]) - 90.0)
        m = _mat_mul(m, _mat_mul(_trans(*xyz), _mat_mul(_rpy(*rpy), _rot_z(q))))
    tx, ty, tz = 0.0, 0.0, TOOL_LEN
    return (
        m[0][0] * tx + m[0][1] * ty + m[0][2] * tz + m[0][3],
        m[1][0] * tx + m[1][1] * ty + m[1][2] * tz + m[1][3],
        m[2][0] * tx + m[2][1] * ty + m[2][2] * tz + m[2][3],
    )


def _solve3(a, b):
    """3x3 线性方程组高斯消元"""
    m = [list(a[i]) + [b[i]] for i in range(3)]
    for i in range(3):
        p = max(range(i, 3), key=lambda r: abs(m[r][i]))
        m[i], m[p] = m[p], m[i]
        if abs(m[i][i]) < 1e-12:
            raise ValueError("singular")
        d = m[i][i]
        for j in range(i, 4):
            m[i][j] /= d
        for r in range(3):
            if r == i:
                continue
            f = m[r][i]
            for j in range(i, 4):
                m[r][j] -= f * m[i][j]
    return [m[i][3] for i in range(3)]


def lift_tip(servo5, height):
    """保持夹爪尖端 xy 不变，把它竖直抬高 height（米）；只调整 j2/j3/j4。
    数值求解本地 FK（带阻尼高斯-牛顿），失败返回 None。
    用途：步进悬停避免戳纸、抓取前先悬停再下降等。"""
    if abs(height) <= 1e-5:
        return [float(v) for v in servo5[:5]]
    p0 = fk_tip(servo5)
    goal = (p0[0], p0[1], p0[2] + height)
    j = [float(v) for v in servo5[:5]]
    for _ in range(15):
        p = fk_tip(j)
        err = (goal[0] - p[0], goal[1] - p[1], goal[2] - p[2])
        if math.sqrt(sum(e * e for e in err)) < 1e-4:
            break
        eps = 0.1
        jac = [[0.0] * 3 for _ in range(3)]
        for col, idx in enumerate((1, 2, 3)):
            jj = list(j)
            jj[idx] += eps
            p1 = fk_tip(jj)
            for r in range(3):
                jac[r][col] = (p1[r] - p[r]) / eps
        lam = 1e-5
        jtj = [
            [
                sum(jac[r][a] * jac[r][b] for r in range(3)) + (lam if a == b else 0.0)
                for b in range(3)
            ]
            for a in range(3)
        ]
        jte = [sum(jac[r][a] * err[r] for r in range(3)) for a in range(3)]
        try:
            d = _solve3(jtj, jte)
        except ValueError:
            return None
        j[1] += d[0]
        j[2] += d[1]
        j[3] += d[2]
        if any(j[k] < 0 or j[k] > 180 for k in (1, 2, 3)):
            return None
    p = fk_tip(j)
    if math.sqrt(sum((p[r] - goal[r]) ** 2 for r in range(3))) > 0.002:
        return None
    return j + [float(servo5[4])]


# ---------------------------------------------------------------- 标定文件读写
def read_xyt(path=None):
    """解析 XYT_config.txt（joint1=.. 格式），返回 ([6 个舵机角], thresh)"""
    path = path or XYT_PATH
    joints = list(DEFAULT_JOINTS)
    thresh = 140
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            for raw in f:
                line = raw.strip()
                if "=" not in line:
                    continue
                k, v = line.split("=", 1)
                k, v = k.strip(), v.strip()
                try:
                    val = int(round(float(v)))
                except ValueError:
                    continue
                if k.startswith("joint") and k[5:].isdigit():
                    idx = int(k[5:]) - 1
                    if 0 <= idx < 6:
                        joints[idx] = val
                elif k == "thresh":
                    thresh = val
    except OSError:
        pass
    return joints, thresh


def load_teach_points():
    try:
        with open(TEACH_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            data = data.get("points", [])
        return data if isinstance(data, list) else []
    except Exception:
        return []


def save_teach_points(points):
    os.makedirs(CONFIG_DIR, exist_ok=True)
    with open(TEACH_PATH, "w", encoding="utf-8") as f:
        json.dump({"points": points}, f, ensure_ascii=False, indent=2)


def load_calibration():
    try:
        with open(CALIB_PATH, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return None


def fit_homography(points):
    """由标定点（像素 u,v ↔ 世界 x,y）拟合像素→世界模型，返回 {'H', 'rmse_mm', 'max_err_mm', 'n'}

    点数 >= 10 时使用 8 参数透视单应（相机斜视台面，边缘存在透视/畸变，单应比仿射更准）；
    点数不足（如仅 4~8 点集中在中间）时退回 6 参数仿射（H 末行 [0,0,1]），避免外推爆炸。
    """
    import numpy as np

    if len(points) < 3:
        raise ValueError("至少需要 3 个标定点（当前 %d 个）" % len(points))
    uv = np.array([[p["u"], p["v"]] for p in points], dtype=np.float64)
    dst = np.array([[p["tcp"][0], p["tcp"][1]] for p in points], dtype=np.float64)

    if len(points) >= 10:
        # 透视单应（h33=1）：
        # x = (h0*u + h1*v + h2) / (h6*u + h7*v + 1)
        # y = (h3*u + h4*v + h5) / (h6*u + h7*v + 1)
        u, v = uv[:, 0], uv[:, 1]
        x, y = dst[:, 0], dst[:, 1]
        z = np.zeros_like(u)
        o = np.ones_like(u)
        A = np.vstack(
            [
                np.column_stack([u, v, o, z, z, z, -u * x, -v * x]),
                np.column_stack([z, z, z, u, v, o, -u * y, -v * y]),
            ]
        )
        b = np.concatenate([x, y])
        h, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
        if not np.all(np.isfinite(h)):
            raise ValueError("标定拟合失败（标定点可能共线，请分散摆放）")
        H = np.array(
            [
                [h[0], h[1], h[2]],
                [h[3], h[4], h[5]],
                [h[6], h[7], 1.0],
            ],
            dtype=np.float64,
        )
        w = H[2, 0] * u + H[2, 1] * v + H[2, 2]
        if np.any(np.abs(w) < 1e-6):
            raise ValueError("单应拟合结果退化（w 接近 0），请检查标定点")
        px = (H[0, 0] * u + H[0, 1] * v + H[0, 2]) / w
        py = (H[1, 0] * u + H[1, 1] * v + H[1, 2]) / w
        pred = np.column_stack([px, py])
        model = "homography"
    else:
        A = np.column_stack([uv[:, 0], uv[:, 1], np.ones(len(points))])
        sol, _, _, _ = np.linalg.lstsq(A, dst, rcond=None)
        if not np.all(np.isfinite(sol)):
            raise ValueError("标定拟合失败（标定点可能共线，请分散摆放）")
        # sol 形状为 (3,2)：sol[k][j] = 第 k 个输入基(u,v,1) 对第 j 个输出(x,y) 的系数
        H = np.array(
            [
                [sol[0][0], sol[1][0], sol[2][0]],
                [sol[0][1], sol[1][1], sol[2][1]],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        pred = A @ sol
        model = "affine"

    err = np.linalg.norm(pred - dst, axis=1) * 1000.0
    result = {
        "H": H.tolist(),
        "rmse_mm": float(np.sqrt(np.mean(err ** 2))),
        "max_err_mm": float(np.max(err)),
        "n": int(len(points)),
        "model": model,
        "ts": time.time(),
    }
    return result


def save_calibration(result):
    os.makedirs(CONFIG_DIR, exist_ok=True)
    with open(CALIB_PATH, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)


# ---------------------------------------------------------------- 机械臂舵机服务
class ArmService:
    """串口舵机控制：单工作线程串行执行 move / jog，支持急停与点动合并"""

    def __init__(self):
        self.lock = threading.RLock()
        self.arm = None
        self.error = ""
        self.status = "初始化中"
        self.estop = False
        self.moving = False
        self._active_kind = ""
        init_joints, _ = read_xyt()
        self.joints = list(init_joints)
        self.tcp = fk_tip(self.joints[:5])
        self._cv = threading.Condition(self.lock)
        self._jobs = collections.deque()
        self._pending_jog = None
        self._started = False
        self._motion_seq = 0   # 动作序号：stop_motion/estop 时递增，用于提前结束当前动作等待

    # ---------- 启动 ----------
    def start(self):
        with self.lock:
            if self._started:
                return
            self._started = True
            threading.Thread(target=self._worker, name="arm-worker", daemon=True).start()
            threading.Thread(target=self._init_arm, name="arm-init", daemon=True).start()

    def _init_arm(self):
        try:
            if hasattr(os, "geteuid") and os.geteuid() == 0:
                # 释放可能被旧进程占用的串口
                os.system("fuser -k /dev/ttyUSB0 2>/dev/null")
                os.system("fuser -k /dev/ttyAMA0 2>/dev/null")
                time.sleep(0.5)
            import Arm_Lib
            arm = Arm_Lib.Arm_Device()
            with self.lock:
                self.arm = arm
                self.error = ""
                self.status = "已急停" if self.estop else "机械臂已就绪"
        except Exception as e:  # noqa: BLE001
            with self.lock:
                self.error = "机械臂初始化失败: %s" % e
                self.status = "机械臂未就绪"

    # ---------- 工具 ----------
    @staticmethod
    def clamp_angle(servo_id, angle):
        lo, hi = GRIPPER_LIMITS if servo_id == 6 else JOINT_LIMITS[servo_id - 1]
        return max(lo, min(hi, angle))

    # ---------- 外部接口 ----------
    def read_actual5(self):
        """读取 1~5 号舵机实际角度（度）。忙/未就绪/急停/读取失败返回 None"""
        with self.lock:
            if (self.arm is None or self.moving or self.estop
                    or self._jobs or self._pending_jog is not None):
                return None
            try:
                vals = [self.arm.Arm_serial_servo_read(i) for i in range(1, 6)]
            except Exception:  # noqa: BLE001
                return None
        if any(v is None for v in vals):
            return None
        return [float(v) for v in vals]

    def read_gripper(self):
        """读取 6 号夹爪舵机实际角度（度）。忙/未就绪/急停/读取失败返回 None"""
        with self.lock:
            if (self.arm is None or self.moving or self.estop
                    or self._jobs or self._pending_jog is not None):
                return None
            try:
                v = self.arm.Arm_serial_servo_read(6)
            except Exception:  # noqa: BLE001
                return None
        return None if v is None else float(v)

    def jog(self, servo_id, angle, time_ms=JOG_TIME_MS):
        """点动单个舵机（拖动滑条用）。返回 (ok, msg)"""
        with self.lock:
            if self.estop:
                return False, "已急停，请先解除急停"
            if self.arm is None:
                return False, "机械臂未就绪：" + (self.error or "初始化中")
            try:
                servo_id = int(servo_id)
                angle = float(angle)
                time_ms = int(time_ms)
            except (TypeError, ValueError):
                return False, "参数无效"
            if not 1 <= servo_id <= 6:
                return False, "舵机编号无效"
            if self._jobs or (self.moving and self._active_kind != "jog"):
                return False, "机械臂正在执行动作，请稍候"
            angle = self.clamp_angle(servo_id, angle)
            time_ms = max(60, min(1000, time_ms))
            self._pending_jog = (servo_id, angle, time_ms)
            self._cv.notify_all()
            return True, ""

    def move_to(self, joints6, time_ms=MOVE_TIME_MS, label="", event=None):
        """运动到 6 个舵机目标角度（j1..j5 + 夹爪）。

        返回 (ok, msg)；event 为可选 threading.Event，动作执行完成（或被停止/急停清空）时 set。
        """
        with self.lock:
            if self.estop:
                return False, "已急停，请先解除急停"
            if self.arm is None:
                return False, "机械臂未就绪：" + (self.error or "初始化中")
            if self.moving or self._jobs or self._pending_jog is not None:
                return False, "机械臂正在执行动作，请稍候"
            if len(joints6) != 6:
                return False, "需要 6 个舵机角度"
            try:
                clean = [
                    int(round(self.clamp_angle(i + 1, float(joints6[i]))))
                    for i in range(6)
                ]
            except (TypeError, ValueError):
                return False, "关节角度无效"
            time_ms = max(100, min(6000, int(time_ms)))
            self._jobs.append((clean, time_ms, label or "运动", event))
            self._cv.notify_all()
            return True, ""

    @staticmethod
    def _release_job_events(jobs):
        for job in jobs:
            ev = job[3] if len(job) > 3 else None
            if ev is not None:
                ev.set()

    def estop_on(self):
        with self.lock:
            self.estop = True
            self._motion_seq += 1
            dropped = list(self._jobs)
            self._jobs.clear()
            self._pending_jog = None
            self._release_job_events(dropped)
            self.status = "已急停"
            self._cv.notify_all()

    def estop_clear(self):
        with self.lock:
            self.estop = False
            self.status = "机械臂已就绪" if self.arm is not None else self.status

    def stop_motion(self):
        """立即中断当前运动并清空后续队列（供一键抓取「停止」按钮使用）。

        已下发的舵机定时运动无法被软件回滚，这里把当前实际角度以 100ms 写回，
        让舵机尽快停住；工作线程会因 _motion_seq 变化提前结束等待。
        """
        with self.lock:
            self._motion_seq += 1
            dropped = list(self._jobs)
            self._jobs.clear()
            self._pending_jog = None
            self._release_job_events(dropped)
            if self.arm is not None and not self.estop:
                current = list(self.joints)
                try:
                    act = [self.arm.Arm_serial_servo_read(i) for i in range(1, 6)]
                    if all(v is not None for v in act):
                        current = [int(round(v)) for v in act] + [int(round(self.joints[5]))]
                    self.arm.Arm_serial_servo_write6_array(current[:6], 100)
                except Exception:  # noqa: BLE001
                    pass
                self.joints = current
                self.tcp = fk_tip(current[:5])
                self.status = "已停止（手动中断）"
            self._cv.notify_all()

    # ---------- 工作线程 ----------
    def _worker(self):
        while True:
            ev = None
            with self._cv:
                while not self._jobs and self._pending_jog is None:
                    self._cv.wait(timeout=0.5)
                if self.estop:
                    dropped = list(self._jobs)
                    self._jobs.clear()
                    self._pending_jog = None
                    self._release_job_events(dropped)
                    continue
                if self._jobs:
                    job = self._jobs.popleft()
                    joints, time_ms, label = job[0], job[1], job[2]
                    ev = job[3] if len(job) > 3 else None
                    kind = "move"
                else:
                    sid, angle, time_ms = self._pending_jog
                    self._pending_jog = None
                    targets = list(self.joints)
                    targets[sid - 1] = int(round(angle))
                    joints, label = targets, ""
                    kind = "jog"
                if self.arm is None:
                    self.moving = False
                    if ev is not None:
                        ev.set()
                    continue
                self.moving = True
                self._active_kind = kind
                self.status = ("执行: " + label) if label else "点动中"
                seq = self._motion_seq
            err_msg = ""
            try:
                self.arm.Arm_serial_servo_write6_array(joints, time_ms)
                with self.lock:
                    self.joints = joints
                    self.tcp = fk_tip(joints[:5])
                # 等待舵机走完；若期间 stop_motion/estop 递增了 _motion_seq 则提前结束
                deadline = time.time() + time_ms / 1000.0
                with self._cv:
                    while self._motion_seq == seq and not self.estop:
                        remain = deadline - time.time()
                        if remain <= 0:
                            break
                        self._cv.wait(timeout=min(remain, 0.1))
                # 未被中断时读回舵机实际角度，用真实姿态更新状态（消除下垂/跟踪误差导致的漂移）
                if self._motion_seq == seq and not self.estop:
                    try:
                        act = [self.arm.Arm_serial_servo_read(i) for i in range(1, 6)]
                        if all(v is not None for v in act):
                            with self.lock:
                                self.joints = [int(round(v)) for v in act] + [joints[5]]
                                self.tcp = fk_tip(act)
                    except Exception:  # noqa: BLE001
                        pass
            except Exception as e:  # noqa: BLE001
                err_msg = "舵机指令失败: %s" % e
            finally:
                with self.lock:
                    if err_msg:
                        self.error = err_msg
                    self.moving = False
                    self._active_kind = ""
                    if self.estop:
                        self.status = "已急停"
                    elif self.arm is not None:
                        self.status = "机械臂已就绪"
                    if ev is not None:
                        ev.set()


# ---------------------------------------------------------------- ROS2 运动学
class Kinematics:
    """通过 ROS2 服务 /dofbot/kinemarics 做 IK 解算"""

    def __init__(self):
        self._lock = threading.Lock()
        self._node = None
        self._cli = None
        self._srv = None
        self.build_error = ""
        self.last_error = ""
        self.last_ik = None

    def init(self):
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.executors import SingleThreadedExecutor
            from dofbot_info.srv import Kinemarics

            if not rclpy.ok():
                rclpy.init(args=None)
            node = Node("web_console_kinematics")
            cli = node.create_client(Kinemarics, "/dofbot/kinemarics")
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            threading.Thread(target=executor.spin, name="kin-spin", daemon=True).start()
            self._srv = Kinemarics
            self._node = node
            self._cli = cli
            self.build_error = ""
        except Exception as e:  # noqa: BLE001
            self.build_error = "运动学节点初始化失败: %s" % e

    def is_ready(self):
        try:
            return bool(self._cli is not None and self._cli.service_is_ready())
        except Exception:  # noqa: BLE001
            return False

    def ik(self, x, y, z=0.15, timeout=5.0):
        """调用 IK，返回 5 个舵机角度（度）。失败抛异常"""
        if self._cli is None:
            raise RuntimeError(self.build_error or "运动学节点未初始化")
        with self._lock:
            deadline = time.time() + min(1.0, timeout)
            while not self._cli.service_is_ready() and time.time() < deadline:
                time.sleep(0.05)
            if not self._cli.service_is_ready():
                raise RuntimeError(
                    "运动学服务 /dofbot/kinemarics 未就绪，请先运行: ros2 run dofbot_moveit dofbot_server"
                )
            req = self._srv.Request()
            req.kin_name = "ik"
            req.tar_x = float(x)
            req.tar_y = float(y)
            req.tar_z = float(z)
            future = self._cli.call_async(req)
            done = threading.Event()
            future.add_done_callback(lambda _f: done.set())
            if not done.wait(timeout):
                self.last_error = "运动学解算超时"
                raise TimeoutError("运动学解算超时")
            res = future.result()
            if res is None:
                self.last_error = "运动学服务无返回"
                raise RuntimeError("运动学服务无返回")
            joints = [
                float(res.joint1),
                float(res.joint2),
                float(res.joint3),
                float(res.joint4),
                float(res.joint5),
            ]
            self.last_error = ""
            self.last_ik = {
                "x": float(x),
                "y": float(y),
                "z": float(z),
                "joints": joints,
                "ts": time.time(),
            }
            return joints
