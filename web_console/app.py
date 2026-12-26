# coding: utf-8
"""DOFBOT 机械臂数字孪生控制台（Flask，端口 5000）

启动前确认：
  1. 终端已执行: source /usr/local/Ascend/ascend-toolkit/set_env.sh && source setenv.sh
  2. 另开终端已启动运动学服务: ros2 run dofbot_moveit dofbot_server
  3. 以 root 运行（或已加入 tty,dialout 组），且 main.py 没有在运行（摄像头/串口互斥）

页面功能：3D 数字孪生（URDF + STL 网格）、关节滑条实时点动、夹爪开合、
笛卡尔目标 IK 预览/执行、回初始位、急停、实时视频、标定点采集与单应拟合、
一键自动抓取（识别当前摆放的 6 类元件并按世界坐标抓取，支持实时步骤显示与停止中断）。
"""

import os
import json
import time
import threading

from flask import (
    Flask,
    render_template,
    Response,
    request,
    jsonify,
    send_from_directory,
    abort,
)

import robot
from robot import (
    ArmService,
    Kinematics,
    read_xyt,
    load_teach_points,
    save_teach_points,
    load_calibration,
    save_calibration,
    fit_homography,
)
from grasp_flow import AutoGraspManager
from vision import ComponentDetector

app = Flask(__name__)
app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 0
app.config["JSON_AS_ASCII"] = False

arm = ArmService()
kin = Kinematics()
auto_grasp = AutoGraspManager(arm, kin)
detector = ComponentDetector()

MOVEIT_DIRS = [
    os.path.join(robot.ROS2_ROOT, "ros2_ws", "src", "dofbot_moveit"),
    os.path.join(robot.ROS2_ROOT, "ros2_ws", "install", "dofbot_moveit", "share", "dofbot_moveit"),
]


def _moveit_dir():
    for d in MOVEIT_DIRS:
        if os.path.isfile(os.path.join(d, "urdf", "dofbot.urdf")):
            return d
    return None


# ---------------------------------------------------------------- 摄像头
class CameraStream:
    """后台线程持续读摄像头并保存最新 JPEG 帧，供 MJPEG 流和前端使用"""

    def __init__(self):
        self.lock = threading.Lock()
        self.jpg = None
        self.ok = False
        self.error = "未启动"
        self._thread = None

    def ensure_started(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._loop, name="camera", daemon=True)
            self._thread.start()

    @staticmethod
    def _open():
        import cv2

        for idx in (0, 1, 2):
            cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                cap.set(cv2.CAP_PROP_FPS, 15)
                return cap
            cap.release()
        return None

    def _loop(self):
        import cv2

        cap = None
        while True:
            if cap is None:
                cap = self._open()
                if cap is None:
                    self.ok = False
                    self.error = "摄像头未就绪"
                    time.sleep(1.0)
                    continue
            try:
                ret, frame = cap.read()
            except Exception:  # noqa: BLE001
                ret, frame = False, None
            if not ret or frame is None:
                try:
                    cap.release()
                except Exception:  # noqa: BLE001
                    pass
                cap = None
                self.ok = False
                self.error = "读取画面失败"
                time.sleep(0.5)
                continue
            ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 78])
            if ok:
                with self.lock:
                    self.jpg = buf.tobytes()
                self.ok = True
                self.error = ""
            time.sleep(0.03)


cam = CameraStream()


# ---------------------------------------------------------------- 启动初始化
_boot_lock = threading.Lock()
_booted = False


@app.before_request
def _boot():
    global _booted
    if _booted:
        return
    with _boot_lock:
        if _booted:
            return
        arm.start()
        kin.init()
        _booted = True


# ---------------------------------------------------------------- 状态
def build_state():
    with arm.lock:
        joints = list(arm.joints)
        tcp = list(arm.tcp)
        moving = arm.moving
        estop = arm.estop
        arm_ready = arm.arm is not None
        arm_error = arm.error
        status = arm.status
    points = load_teach_points()
    calib = load_calibration()
    return {
        "joints": joints,
        "tcp": [round(v, 4) for v in tcp],
        "moving": moving,
        "estop": estop,
        "status": status,
        "arm_ready": arm_ready,
        "arm_error": arm_error,
        "kin_ready": kin.is_ready(),
        "kin_error": kin.last_error or kin.build_error,
        "camera": {"ok": cam.ok, "error": cam.error},
        "home": list(read_xyt()[0]),
        "limits": {"joints": robot.JOINT_LIMITS, "gripper": list(robot.GRIPPER_LIMITS)},
        "teach_count": len(points),
        "calibrated": bool(calib),
        "calibration": (
            {"rmse_mm": round(calib.get("rmse_mm", 0), 3), "n": calib.get("n")} if calib else None
        ),
        "grasp": auto_grasp.public_state(),
        "ts": round(time.time(), 2),
    }


def _json_body():
    return request.get_json(force=True, silent=True) or {}


# ---------------------------------------------------------------- 页面与静态资源
@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/state")
def api_state():
    return jsonify(build_state())


@app.route("/api/events")
def api_events():
    def gen():
        try:
            while True:
                payload = json.dumps(build_state(), ensure_ascii=False)
                yield "data: %s\n\n" % payload
                time.sleep(0.2)
        except GeneratorExit:
            return

    return Response(
        gen(),
        mimetype="text/event-stream",
        headers={
            "Cache-Control": "no-cache",
            "Connection": "keep-alive",
            "X-Accel-Buffering": "no",
        },
    )


@app.route("/api/robot")
def api_robot():
    d = _moveit_dir()
    if not d:
        return jsonify({"ok": False, "error": "未找到 dofbot.urdf，检查路径: %s" % ", ".join(MOVEIT_DIRS)})
    path = os.path.join(d, "urdf", "dofbot.urdf")
    with open(path, "r", encoding="utf-8") as f:
        urdf = f.read()
    # 把 package://dofbot_moveit/meshes/xxx.STL 改写成 /api/mesh/xxx.STL
    urdf = urdf.replace("package://dofbot_moveit/meshes/", "/api/mesh/")
    return jsonify({"ok": True, "urdf": urdf})


@app.route("/api/mesh/<path:name>")
def api_mesh(name):
    d = _moveit_dir()
    if not d:
        abort(404)
    mesh_dir = os.path.join(d, "meshes")
    safe = os.path.basename(name)
    if not os.path.isfile(os.path.join(mesh_dir, safe)):
        abort(404)
    return send_from_directory(mesh_dir, safe, max_age=86400)


@app.route("/api/video_feed")
def api_video_feed():
    cam.ensure_started()

    def gen():
        try:
            while True:
                with cam.lock:
                    jpg = cam.jpg
                if jpg:
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                time.sleep(0.066)
        except GeneratorExit:
            return

    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


# ---------------------------------------------------------------- 控制接口
@app.route("/api/joint", methods=["POST"])
def api_joint():
    data = _json_body()
    try:
        ok, msg = arm.jog(data.get("servo"), data.get("angle"), data.get("time_ms", robot.JOG_TIME_MS))
    except Exception as e:  # noqa: BLE001
        ok, msg = False, str(e)
    return jsonify({"ok": ok, "error": msg})


@app.route("/api/gripper", methods=["POST"])
def api_gripper():
    data = _json_body()
    ok, msg = arm.jog(6, data.get("angle"), data.get("time_ms", 300))
    return jsonify({"ok": ok, "error": msg})


@app.route("/api/home", methods=["POST"])
def api_home():
    joints, _ = read_xyt()
    ok, msg = arm.move_to(joints, 2500, "回初始位")
    return jsonify({"ok": ok, "error": msg, "joints": joints})


@app.route("/api/ik", methods=["POST"])
def api_ik():
    data = _json_body()
    try:
        x = float(data.get("x"))
        y = float(data.get("y"))
        z = float(data.get("z", 0.15))
    except (TypeError, ValueError):
        return jsonify({"ok": False, "error": "坐标参数无效"})
    execute = bool(data.get("execute", False))
    try:
        joints5 = kin.ik(x, y, z)
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "error": str(e)})
    clamped = []
    clipped = False
    for j, (lo, hi) in zip(joints5, robot.JOINT_LIMITS):
        cj = max(lo, min(hi, j))
        if abs(cj - j) > 0.05:
            clipped = True
        clamped.append(round(cj, 1))
    result = {
        "ok": True,
        "joints": [round(j, 1) for j in joints5],
        "clamped_joints": clamped,
        "clipped": clipped,
        "target": [x, y, z],
    }
    if execute:
        with arm.lock:
            grip = arm.joints[5]
        ok, msg = arm.move_to(clamped + [grip], 2500, "笛卡尔移动(%.3f, %.3f)" % (x, y))
        result["executed"] = ok
        result["message"] = msg
    return jsonify(result)


@app.route("/api/step", methods=["POST"])
def api_step():
    """以当前 TCP 为基准做笛卡尔步进（±X/±Y），用于手动对准标定点"""
    data = _json_body()
    try:
        dx = float(data.get("dx", 0.0))
        dy = float(data.get("dy", 0.0))
        time_ms = int(data.get("time_ms", 800))
        # hover_mm 可为负（-30~+80mm）：负值表示相对台面下压（测量真实指尖与台面偏差用）
        hover = max(-0.03, min(0.08, float(data.get("hover_mm", 0.0)) / 1000.0))
    except (TypeError, ValueError):
        return jsonify({"ok": False, "error": "步进参数无效"})
    with arm.lock:
        tcp = list(arm.tcp)
        grip = arm.joints[5]
    tx, ty = tcp[0] + dx, tcp[1] + dy
    try:
        joints5 = kin.ik(tx, ty, 0.15)
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "error": str(e)})
    notice = ""
    if hover > 0:
        lifted = robot.lift_tip(joints5, hover)
        if lifted is not None:
            joints5 = lifted
        else:
            notice = "悬停高度求解失败，已按台面高度执行"
    clamped, clipped = [], False
    for j, (lo, hi) in zip(joints5, robot.JOINT_LIMITS):
        cj = max(lo, min(hi, j))
        if abs(cj - j) > 0.05:
            clipped = True
        clamped.append(round(cj, 1))
    ok, msg = arm.move_to(
        clamped + [grip],
        time_ms,
        "步进 X%+.0fmm Y%+.0fmm 悬停%.0fmm" % (dx * 1000, dy * 1000, hover * 1000),
    )
    return jsonify(
        {
            "ok": ok,
            "error": msg,
            "target": [round(tx, 4), round(ty, 4)],
            "joints": clamped,
            "clipped": clipped,
            "notice": notice,
        }
    )


@app.route("/api/estop", methods=["POST"])
def api_estop():
    arm.estop_on()
    return jsonify({"ok": True})


@app.route("/api/estop/clear", methods=["POST"])
def api_estop_clear():
    arm.estop_clear()
    return jsonify({"ok": True})


# ---------------------------------------------------------------- 一键自动抓取
@app.route("/api/grasp/targets")
def api_grasp_targets():
    """返回最近一次识别得到的待抓取元件（编号 1~6）"""
    targets = [
        {k: v for k, v in t.items() if not k.startswith("_")}
        for t in auto_grasp.targets()
    ]
    return jsonify({"ok": True, "count": len(targets), "targets": targets})


@app.route("/api/grasp/detect", methods=["POST"])
def api_grasp_detect():
    """对当前摄像头画面做一次元件识别（复用 ComponentIdentify + 单应标定），刷新目标 1~6"""
    if auto_grasp.is_active():
        return jsonify({"ok": False, "error": "抓取进行中，暂不能刷新识别"})
    with cam.lock:
        jpg = cam.jpg
    if not cam.ok or not jpg:
        msg = "摄像头未就绪：" + (cam.error or "暂无画面")
        auto_grasp.set_detections([], time.time(), msg)
        return jsonify({"ok": False, "error": msg})
    try:
        targets = detector.detect_jpeg(jpg)
    except Exception as e:  # noqa: BLE001
        msg = "元件识别失败：%s" % e
        auto_grasp.set_detections([], time.time(), msg)
        return jsonify({"ok": False, "error": msg})
    ts = time.time()
    auto_grasp.set_detections(targets, ts, "")
    return jsonify({"ok": True, "count": len(targets), "targets": targets, "ts": round(ts, 2)})


@app.route("/api/grasp/start", methods=["POST"])
def api_grasp_start():
    data = _json_body()
    ok, msg, target_id = auto_grasp.start(data.get("target_id"))
    return jsonify({"ok": ok, "error": msg, "target_id": target_id})


@app.route("/api/grasp/stop", methods=["POST"])
def api_grasp_stop():
    ok, msg = auto_grasp.stop()
    return jsonify({"ok": ok, "error": msg})


# ---------------------------------------------------------------- 标定点 & 标定拟合
@app.route("/api/teach_points", methods=["GET", "DELETE"])
def api_teach_points():
    if request.method == "DELETE":
        save_teach_points([])
        return jsonify({"ok": True, "count": 0})
    points = load_teach_points()
    return jsonify({"ok": True, "count": len(points), "points": points})


@app.route("/api/teach_point", methods=["POST"])
def api_teach_point():
    data = _json_body()
    try:
        u = float(data.get("u"))
        v = float(data.get("v"))
    except (TypeError, ValueError):
        return jsonify({"ok": False, "error": "像素坐标无效"})
    with arm.lock:
        cmd_tcp = [round(val, 5) for val in arm.tcp]
        cmd_joints = list(arm.joints)
    # 优先用舵机实际角度算 TCP（消除舵机下垂/跟踪误差）；读不到时退回指令角
    actual5 = arm.read_actual5()
    if actual5 is not None:
        tcp = [round(val, 5) for val in robot.fk_tip(actual5)]
        joints = [int(round(v)) for v in actual5] + [int(round(cmd_joints[5]))]
        source = "actual"
    else:
        tcp = cmd_tcp
        joints = cmd_joints
        source = "cmd"
    points = load_teach_points()
    points.append({
        "u": round(u, 2), "v": round(v, 2),
        "tcp": tcp, "joints": joints,
        "cmd_tcp": cmd_tcp, "cmd_joints": cmd_joints,
        "source": source, "ts": time.time(),
    })
    save_teach_points(points)
    print(f"📍 记录标定点 #{len(points)} 像素({u:.0f},{v:.0f}) -> TCP({tcp[0]:.4f},{tcp[1]:.4f}) "
          f"[{'实际舵机角' if source == 'actual' else '指令角'}] 指令TCP({cmd_tcp[0]:.4f},{cmd_tcp[1]:.4f})")
    return jsonify({"ok": True, "count": len(points), "tcp": tcp, "cmd_tcp": cmd_tcp,
                    "source": source, "actual5": actual5})


@app.route("/api/calibrate/fit", methods=["POST"])
def api_calibrate_fit():
    points = load_teach_points()
    try:
        result = fit_homography(points)
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "error": str(e)})
    save_calibration(result)
    return jsonify({"ok": True, "rmse_mm": result["rmse_mm"], "max_err_mm": result["max_err_mm"], "n": result["n"]})


@app.route("/api/calibration")
def api_calibration():
    calib = load_calibration()
    if not calib:
        return jsonify({"ok": False, "error": "尚未标定"})
    return jsonify({"ok": True, "calibration": calib})


if __name__ == "__main__":
    cam.ensure_started()
    print("=" * 60)
    print("DOFBOT 机械臂数字孪生控制台: http://0.0.0.0:5000")
    print("提示: 请确保已 source setenv.sh 且 dofbot_server 正在运行")
    print("=" * 60)
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
