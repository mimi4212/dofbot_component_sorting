#!/usr/bin/env python3
# coding: utf-8

import os
import sys
import math
import time
import cv2 as cv
import numpy as np
from time import sleep
import rclpy
from rclpy.node import Node
from dofbot_info.srv import Kinemarics
import threading
from flask import Flask, Response

latest_sorting_frame = None
frame_lock = threading.Lock()
stream_app = Flask(__name__)

@stream_app.after_request
def add_cors_headers(response):
    response.headers['Access-Control-Allow-Origin'] = '*'
    response.headers['Access-Control-Allow-Methods'] = 'GET, POST, OPTIONS, HEAD'
    response.headers['Access-Control-Allow-Headers'] = '*'
    response.headers['Access-Control-Max-Age'] = '86400'
    return response

# 处理OPTIONS预检请求
@stream_app.route('/video_feed', methods=['OPTIONS'])
def handle_options():
    return '', 204

def generate_sorting_frames():
    """视频流生成器"""
    global latest_sorting_frame, frame_lock
    # 立即创建默认画面
    default_frame = np.zeros((480, 640, 3), dtype=np.uint8)
    cv.putText(default_frame, "电子元件智能分拣系统", (160, 200), 
               cv.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
    cv.putText(default_frame, "等待摄像头初始化...", (190, 260), 
               cv.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    
    while True:
        with frame_lock:
            if latest_sorting_frame is None:
                frame = default_frame.copy()
            else:
                frame = latest_sorting_frame.copy()
        
        # 强制编码输出
        try:
            ret, buffer = cv.imencode('.jpg', frame, [cv.IMWRITE_JPEG_QUALITY, 70])
            if ret:
                frame_bytes = buffer.tobytes()
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')
        except Exception as e:
            print(f"视频流编码错误：{e}")
        
        sleep(0.05)  #20帧每秒

@stream_app.route('/video_feed')
def video_feed():
    return Response(generate_sorting_frames(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

def run_stream_server():
    """后台运行视频流服务器"""
    stream_app.run(host='0.0.0.0', port=5001, debug=False, threaded=True)

PROJECT_ROOT = "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting"
CONFIG_DIR = os.path.join(PROJECT_ROOT, "config")
OUTPUT_DIR = os.path.join(PROJECT_ROOT, "dofbot_component_sorting", "output")

sys.path.insert(0, PROJECT_ROOT)
os.makedirs(OUTPUT_DIR, exist_ok=True)

print(f"✅ 项目根目录：{PROJECT_ROOT}")

try:
    import Arm_Lib
    from dofbot_component_sorting.utils import (
        ComponentIdentify,
        read_XYT
    )
    from dofbot_component_sorting.utils.arm_kin import fk_tip, lift_tip
    print("✅ 成功导入所有工具")
except Exception as e:
    print(f"❌ 导入失败：{e}")
    import traceback
    traceback.print_exc()
    sys.exit(1)

#ROS2运动学客户端
#调用ROS2逆运动学服务
class KinematicClient(Node):
    def __init__(self):
        super().__init__('kinematic_client')
        self.cli = self.create_client(Kinemarics, '/dofbot/kinemarics')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待运动学服务启动...')
        self.req = Kinemarics.Request()
        self.get_logger().info("运动学服务连接成功！")

    def calculate_joints(self, x, y, z=0.15, timeout_sec=5.0):
        """调用逆运动学解算"""
        self.req.kin_name = 'ik'
        self.req.tar_x = x
        self.req.tar_y = y
        self.req.tar_z = z
        future = self.cli.call_async(self.req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        
        if future.done() and future.result() is not None:
            joints = [
                future.result().joint1,
                future.result().joint2,
                future.result().joint3,
                future.result().joint4,
                future.result().joint5
            ]
            self.get_logger().info(f"✅ 解算成功：{[round(j,1) for j in joints]}")
            return joints
        else:
            self.get_logger().error(f"❌ 运动学解算失败（超时{timeout_sec}秒）")
            return None

#全局配置
#6个元件的放置位置
PLACE_POSITIONS = {
    "battery": [135, 43, 50, 41, 90, 0],  #左下
    "capacitor": [150, 58, 35, 30, 90, 0],   #左中
    "cement_resistor": [170, 65, 28, 23, 90, 0], #左上
    "relay": [10, 65, 28, 23, 90, 0],   #右下
    "switch1": [30, 58, 35, 30, 90, 0],   #右中
    "switch2": [45, 43, 50, 41, 90, 0]    #右上
}

# 多放料槽位：每个类别 2 个槽位（主槽 + 备用槽）。备用槽位只把底座 J1 偏转 5°
#（落点横向错开约 1.5~2cm，仍在各自放料区域内）；同类多件时轮流放置，避免叠在一起。
PLACE_SLOTS = {
    "battery": [[135, 43, 50, 41, 90, 0], [130, 43, 50, 41, 90, 0]],
    "capacitor": [[150, 58, 35, 30, 90, 0], [145, 58, 35, 30, 90, 0]],
    "cement_resistor": [[170, 65, 28, 23, 90, 0], [165, 65, 28, 23, 90, 0]],
    "relay": [[10, 65, 28, 23, 90, 0], [15, 65, 28, 23, 90, 0]],
    "switch1": [[30, 58, 35, 30, 90, 0], [35, 58, 35, 30, 90, 0]],
    "switch2": [[45, 43, 50, 41, 90, 0], [50, 43, 50, 41, 90, 0]],
}

#参数表
GRIPPER_CONFIG = {
    "battery": {
        "base_angle": 30,
        "pixel_coeff": 0.35,
        "close_angle": 130,
        "min_open": 110,
        "max_open": 130,
        "pregrasp_open": 30,     # 宽开下降到台面附近闭合（大而高的元件）
        "grasp_drop_mm": 2,
        "auto_retry": True       # 仅按“抬起后变松(滑脱)”判失败；空夹时读回与夹住相近无法区分，不误判
    },
    # 电容（黑色立式电解电容 Ø≈21mm 高≈47mm，圆柱易滚动：全开 30° 闭合前扫会推走；
    #       预张 105° 在中心位置可稳定夹起，但远角标定偏差几毫米时开口余量不足会把圆柱推滚走，
    #       故预张再放大到 98° 留对位余量；抬高 12mm、闭合 155° 加力）
    "capacitor": {
        "base_angle": 30,
        "pixel_coeff": 0.32,
        "close_angle": 155,
        "min_open": 135,
        "max_open": 155,
        "pregrasp_open": 98,
        "grasp_drop_mm": -12,
        "auto_retry": True,
        "empty_check": True
    },
    # 水泥电阻（长条大块卧放，宽≈39mm 高≈10mm：实测全开 30°低抓 + 闭合 143° 可夹起，
    #             只按“抬起后变松”判滑脱，不做空夹判重避免误判）
    "cement_resistor": {
        "base_angle": 30,
        "pixel_coeff": 0.28,
        "close_angle": 143,
        "min_open": 120,
        "max_open": 143,
        "pregrasp_open": 30,
        "grasp_drop_mm": 2,
        "auto_retry": True
    },
    # 继电器（黑色方块立放 ≈25mm：全开 30°低抓可夹到，但 147° 时读回 145° 仅挡住 2° 偏浅，
    #         第 1 轮曾在搬运中滑落；闭合角加到 152° 加力夹稳）
    "relay": {
        "base_angle": 30,
        "pixel_coeff": 0.15,
        "close_angle": 152,
        "min_open": 125,
        "max_open": 152,
        "pregrasp_open": 30,
        "grasp_drop_mm": 2,
        "auto_retry": True
    },
    # 开关1（矮小圆按钮开关：预张 110° 再下降，留出对位余量防指头压到元件；
    #          抬高 15mm 防戳台面；闭合 155° 加力。120° 开口偏窄，位置有偏差时会推走元件）
    "switch1": {
        "base_angle": 30,
        "pixel_coeff": 0.22,
        "close_angle": 155,
        "min_open": 120,
        "max_open": 155,
        "pregrasp_open": 110,
        "grasp_drop_mm": -15,
        "auto_retry": True,    # 抬起后读回仍≈闭合到底 → 判定空夹，向机械臂方向内移后重试一次
        "empty_check": True
    },
    # 开关2（扁平薄型开关：抬高 15mm 时指尖只到它顶面、夹空；改为抬高 6mm 让指尖落到两侧）
    "switch2": {
        "base_angle": 30,
        "pixel_coeff": 0.18,
        "close_angle": 155,
        "min_open": 120,
        "max_open": 155,
        "pregrasp_open": 110,
        "grasp_drop_mm": -6,
        "auto_retry": True,
        "empty_check": True
},
    # 未知元件
    "default": {
        "base_angle": 30,
        "pixel_coeff": 0.22,
        "close_angle": 140,
        "min_open": 120,
        "max_open": 150,
        "pregrasp_open": 30,
        "grasp_drop_mm": 2
    }
}

# 完全张开角度
GRIPPER_FULL_OPEN = 30
# 机械臂动作速度
MOVE_SPEED=2500
# 下降/夹爪/抬起 速度（毫秒，越小越快）
DESCEND_SPEED=1200
GRIPPER_SPEED=1200
LIFT_SPEED=1500
# 初始位->目标位的关节插值比例，取 80% 处作为悬空过渡位（尖端约在台面上方 3.5cm）
APPROACH_BLEND=0.8
# 抓取高度补偿（毫米）：正=下压，负=抬高。默认按元件类别在 GRIPPER_CONFIG 的 grasp_drop_mm 配置；
# 如设置环境变量 DOFBOT_GRASP_DROP_MM 则全局强制覆盖（便于现场快速试高度）。
_DROP_ENV = os.environ.get("DOFBOT_GRASP_DROP_MM")
GRASP_DROP_MM = float(_DROP_ENV) if _DROP_ENV not in (None, "") else None
# 抓取点径向微调（毫米，正=朝机械臂方向/向里平移，负=向外）：用于修正夹持点整体偏外侧的问题
GRASP_TRIM_MM = float(os.environ.get("DOFBOT_GRASP_TRIM_MM", "8"))
# 开关空夹重试时额外向里平移的距离（毫米）
RETRY_INWARD_MM = float(os.environ.get("DOFBOT_RETRY_INWARD_MM", "4"))
# 舵机闭环：读实际角度并迭代修正，使真实指尖到达目标点
CLOSED_LOOP_ENABLED=True
CLOSED_LOOP_TOL_MM=2.5
CLOSED_LOOP_MAX_ITER=3
# 最多分拣轮次
MAX_ROUNDS=3

def calculate_gripper_angles(name, w, h):
    """
    自适应计算夹爪张开和闭合角度
    """
    config = GRIPPER_CONFIG.get(name, GRIPPER_CONFIG["default"])
    #取最短边
    grip_width = min(w, h)
    #张开角度
    open_angle = config["base_angle"] + grip_width * config["pixel_coeff"]
    #安全限制
    open_angle=max(config["min_open"], min(config["max_open"], open_angle))
    close_angle = config["close_angle"]
    
    print(f"      📏 元件尺寸：{int(w)}x{int(h)} 像素，夹取宽度：{int(grip_width)} 像素")
    print(f"      🤖 夹爪参数：张开 {int(open_angle)}°，闭合 {int(close_angle)}°")
    
    return int(open_angle), int(close_angle)

def capture_and_analyze(cap, identifier, save_path=None):
    """拍照并分析所有元件"""
    global latest_sorting_frame, frame_lock
    
    #清空摄像头缓冲区
    for _ in range(5):
        ret, frame = cap.read()
        if ret:
            with frame_lock:
                latest_sorting_frame = frame.copy()
        else:
            break
        sleep(0.05)
    for retry in range(3):
        ret, img = cap.read()
        if ret and img is not None:
            with frame_lock:
                latest_sorting_frame = img.copy()
            break
        print(f"   ⚠️  拍照失败，重试第 {retry+1} 次...")
        sleep(0.5)
    
    if not ret or img is None:
        print("   ❌ 拍照失败")
        return None, []
    
    img = cv.resize(img, (640, 480))
    
    try:
        img_draw, components = identifier.get_pos(img)
        with frame_lock:
            latest_sorting_frame = img_draw.copy()
    except Exception as e:
        print(f"   ❌ 推理失败：{e}")
        return img, []
    if save_path:
        cv.imwrite(save_path, img_draw)
        print(f"   📸 已保存实时照片：{save_path}")
    return img_draw, components

def _blend_joints5(a, b, s):
    """5 个关节从 a 线性插值到 b 的 s 处"""
    return [int(round(float(a[i]) + (float(b[i]) - float(a[i])) * s)) for i in range(5)]


def _read_gripper(arm):
    """读 6 号夹爪舵机实际角度（度）；失败返回 None"""
    try:
        v = arm.Arm_serial_servo_read(6)
    except Exception:
        return None
    return None if v is None else float(v)


def _report_grip(arm, close_angle, stage):
    """打印夹爪实际角度，判断是否夹到东西（被元件挡住则实际角 < 指令角）"""
    g = _read_gripper(arm)
    if g is None:
        print(f"      （{stage}）夹爪舵机读回失败")
        return None
    if g >= close_angle - 3:
        print(f"      （{stage}）夹爪读回 {g:.0f}°（指令 {close_angle}°）⚠️ 接近闭合到底（可能未夹到或夹得偏浅）")
    else:
        print(f"      （{stage}）夹爪读回 {g:.0f}°（指令 {close_angle}°）✅ 被挡住，已夹到")
    return g


def _read_servos5(arm):
    """读 1~5 号舵机实际角度（度）；任何异常返回 None"""
    try:
        vals = [arm.Arm_serial_servo_read(i) for i in range(1, 6)]
    except Exception:
        return None
    if any(v is None for v in vals):
        return None
    return [float(v) for v in vals]


def apply_grasp_trim(x, y, trim_mm):
    """把抓取目标点沿“指向机械臂基座原点”的径向平移 trim_mm（正=向里/朝机械臂，负=向外）"""
    if abs(trim_mm) < 0.01:
        return x, y
    r = math.hypot(x, y)
    if r < 1e-6:
        return x, y
    return x - x / r * trim_mm / 1000.0, y - y / r * trim_mm / 1000.0


def move_to_joints_accurate(arm, target5, gripper_angle, time_ms, label=""):
    """移动到指定 5 关节目标：发送指令后读舵机实际角度，按 FK 误差在关节空间补差，
    让真实指尖收敛到 fk_tip(target5) 附近（消除舵机下垂/跟踪误差）。
    读不到实际角度时自动退化为单次开环指令。"""
    target5 = [float(v) for v in target5]
    goal = fk_tip(target5)
    cmd = [int(round(v)) for v in target5]
    for it in range(CLOSED_LOOP_MAX_ITER + 1):
        arm.Arm_serial_servo_write6_array(cmd + [int(gripper_angle)], time_ms)
        sleep(time_ms / 1000.0 + 0.2)
        if not CLOSED_LOOP_ENABLED:
            return cmd
        actual = _read_servos5(arm)
        if actual is None:
            print(f"      （{label}）未读到舵机角度，跳过闭环")
            return cmd
        tip = fk_tip(actual)
        err_mm = math.sqrt(sum((goal[k] - tip[k]) ** 2 for k in range(3))) * 1000.0
        if err_mm <= CLOSED_LOOP_TOL_MM or it == CLOSED_LOOP_MAX_ITER:
            print(f"      （{label}）闭环结束：实际角{[int(round(v)) for v in actual]} 指尖误差 {err_mm:.1f}mm")
            return cmd
        delta = [target5[k] - actual[k] for k in range(5)]
        print(f"      （{label}）闭环修正#{it + 1}：实际角{[int(round(v)) for v in actual]} "
              f"误差 {err_mm:.1f}mm，补差 {[round(d, 1) for d in delta]}")
        cmd = [int(round(max(0.0, min(180.0, cmd[k] + delta[k])))) for k in range(5)]
    return cmd


def grab_component(arm, init_joints, target_joints, place_joints, gripper_open_angle, gripper_close_angle, cls_name=""):
    """
    夹取（M2 精确版）
    说明：IK 服务返回的 5 个关节已使夹爪尖端落在目标点台面处（z≈0，已验证），
    因此不再对关节加固定偏移（旧版 j2-10/j3+10/j4+8 会把落点往后拉 3cm，导致抓空）。
    轨迹：初始位 → 过渡位(初始位到目标位 80% 插值，尖端悬空约 3.5cm) → 目标位慢速下降
          → 闭合夹爪 → 过渡位 → 初始位 → 放置位 → 张开 → 初始位
    每类元件的预张角/高度补偿在 GRIPPER_CONFIG 的 pregrasp_open / grasp_drop_mm 配置：
      - 电池等大件：全开 30° 下降到台面附近闭合（grasp_drop_mm 正=下压）
      - 开关等矮小件：预张 110° 再下降、抬高 15mm，闭合时只做小行程夹紧，避免指头前伸把元件扫跑
    """
    cfg = GRIPPER_CONFIG.get(cls_name, GRIPPER_CONFIG["default"])
    pregrasp_open = int(cfg.get("pregrasp_open", GRIPPER_FULL_OPEN))
    drop_mm = GRASP_DROP_MM if GRASP_DROP_MM is not None else float(cfg.get("grasp_drop_mm", 2.0))
    # 现场免改代码快速试参（仅对开关类生效）：DOFBOT_SWITCH_PREOPEN / DOFBOT_SWITCH_DROP_MM
    if cls_name in ("switch1", "switch2"):
        if os.environ.get("DOFBOT_SWITCH_PREOPEN"):
            pregrasp_open = int(float(os.environ["DOFBOT_SWITCH_PREOPEN"]))
        if os.environ.get("DOFBOT_SWITCH_DROP_MM"):
            drop_mm = float(os.environ["DOFBOT_SWITCH_DROP_MM"])
    # 通用现场试参（只作用于指定类别）：
    #   DOFBOT_TUNE=<类别名> 配合 DOFBOT_TUNE_PREOPEN / DOFBOT_TUNE_DROP / DOFBOT_TUNE_CLOSE
    if os.environ.get("DOFBOT_TUNE", "").strip() == cls_name:
        if os.environ.get("DOFBOT_TUNE_PREOPEN"):
            pregrasp_open = int(float(os.environ["DOFBOT_TUNE_PREOPEN"]))
        if os.environ.get("DOFBOT_TUNE_DROP"):
            drop_mm = float(os.environ["DOFBOT_TUNE_DROP"])
        if os.environ.get("DOFBOT_TUNE_CLOSE"):
            gripper_close_angle = int(float(os.environ["DOFBOT_TUNE_CLOSE"]))
    base5 = [float(v) for v in target_joints[:5]]
    if any(v < 0 or v > 180 for v in base5):
        print(f"   ❌ IK 关节超出范围：{[round(v, 1) for v in base5]}，跳过")
        return False
    # 高度补偿（可正可负）：保持 xy 不变，把尖端竖直移动 drop_mm（正=下压，负=抬高）
    if abs(drop_mm) > 0.01:
        lowered = lift_tip(base5, -drop_mm / 1000.0)
        if lowered is not None:
            base5 = [float(v) for v in lowered[:5]]
        else:
            print("   ⚠️ 高度补偿求解失败，使用 IK 原始关节")
    home5 = [float(v) for v in init_joints[:5]]
    wp = _blend_joints5(home5, base5, APPROACH_BLEND)
    tgt = [int(round(v)) for v in base5]
    # 自检：确认 IK 关节下尖端确实落在台面附近
    tip = fk_tip(base5)
    print(f"   🚀 开始夹取：目标关节({base5[0]:.1f}, {base5[1]:.1f}, {base5[2]:.1f}, {base5[3]:.1f}, {base5[4]:.1f})"
          f"  尖端自检=({tip[0]*1000:.1f}, {tip[1]*1000:.1f}, {tip[2]*1000:.1f})mm")
    if tip[2] > 0.03:
        print("   ⚠️ 尖端高度偏高（z > 3cm），IK 结果可能异常")
    try:
        print(f"   1/7 移动到目标上方过渡位（夹爪预张 {pregrasp_open}°）...")
        arm.Arm_serial_servo_write6_array(wp + [pregrasp_open], MOVE_SPEED)
        sleep(MOVE_SPEED / 1000.0 + 0.2)
        print("   2/7 下降到抓取位...")
        move_to_joints_accurate(arm, base5, pregrasp_open, DESCEND_SPEED, "下降抓取位")
        print(f"   3/7 闭合夹爪抓取（角度：{gripper_close_angle}°）...")
        arm.Arm_serial_servo_write(6, gripper_close_angle, GRIPPER_SPEED)
        sleep(GRIPPER_SPEED / 1000.0 + 0.3)
        g_close = _report_grip(arm, gripper_close_angle, "闭合后")
        print("   4/7 抬起并回到初始位...")
        arm.Arm_serial_servo_write6_array(wp + [gripper_close_angle], LIFT_SPEED)
        sleep(LIFT_SPEED / 1000.0 + 0.2)
        arm.Arm_serial_servo_write6_array(
            [int(round(v)) for v in home5] + [gripper_close_angle], MOVE_SPEED)
        sleep(MOVE_SPEED / 1000.0 + 0.2)
        g_lift = _report_grip(arm, gripper_close_angle, "抬起后")
        held = True
        if cfg.get("auto_retry"):
            slipped = (g_lift is not None and g_close is not None and g_lift - g_close >= 5)
            # 空夹判定：抬起后读回 ≥ 指令−2°（cmd155 时空夹读回 153~154；夹住圆柱类读回 149~152，避免误判）
            empty = (cfg.get("empty_check") and g_lift is not None and g_lift >= gripper_close_angle - 2)
            if slipped:
                held = False
                print("   ⚠️ 抬起后夹爪明显变松（滑脱/掉落）：跳过放置，内移目标后重试")
            elif empty:
                held = False
                print("   ⚠️ 抬起后读回≈闭合到底，判定为空夹：跳过放置，内移目标后重试")
        if held:
            print("   5/7 移动到放置位置...")
            move_to_joints_accurate(arm, [place_joints[0], place_joints[1], place_joints[2],
                                          place_joints[3], place_joints[4]],
                                    gripper_close_angle, MOVE_SPEED, "放置位")
            print("   6/7 张开夹爪放置...")
            arm.Arm_serial_servo_write(6, GRIPPER_FULL_OPEN, GRIPPER_SPEED)
            sleep(GRIPPER_SPEED / 1000.0 + 0.2)
        else:
            print("   5/7 张开夹爪（本次空夹，不放置）...")
            arm.Arm_serial_servo_write(6, GRIPPER_FULL_OPEN, GRIPPER_SPEED)
            sleep(GRIPPER_SPEED / 1000.0 + 0.2)
        print("   7/7 回到初始位置...")
        arm.Arm_serial_servo_write6_array(init_joints, MOVE_SPEED)
        sleep(MOVE_SPEED / 1000.0 + 0.2)

        print("   ✅ 夹取完成" if held else "   ⚠️ 本次未夹到，准备重试")
        return held
    except Exception as e:
        print(f"   ❌ 夹取过程出错：{e}")
        return False

# 主函数
def main():
    print("="*60)
    print("🚀 电子元件智能分拣系统启动")
    print("💡 机械臂移动速度：2500毫秒/步")
    print("💡 视频流地址：http://0.0.0.0:5001/video_feed")
    print("="*60)
    # 启动内置视频流服务器
    stream_thread = threading.Thread(target=run_stream_server, daemon=True)
    stream_thread.start()
    #初始化ROS2和运动学客户端
    rclpy.init()
    kinematic_client = KinematicClient()
    init_joints = None
    try:
        #系统初始化。。。
        print("\n🔧 步骤1：系统初始化...")
        #释放所有硬件资源
        print("   释放串口和摄像头资源...")
        os.system("sudo fuser -k /dev/ttyUSB0 2>/dev/null")
        os.system("sudo fuser -k /dev/video* 2>/dev/null")
        sleep(2)
        #初始化机械臂
        print("   初始化机械臂...")
        arm = Arm_Lib.Arm_Device()
        #读取标定参数
        print("   读取标定参数...")
        XYT_path = os.path.join(CONFIG_DIR, "XYT_config.txt")
        init_joints, threshold = read_XYT(XYT_path)
        print(f"   ✅ 标定参数读取成功")
        print(f"      初始关节角度：{init_joints}")
        #机械臂回到初始位置
        print("   机械臂回到初始位置...")
        arm.Arm_serial_servo_write6_array(init_joints, MOVE_SPEED)
        sleep(2.5)
        print("   ✅ 机械臂就位")
        #加载AI识别模型
        print("   加载AI识别模型...")
        identifier = ComponentIdentify(test_mode=False)
        print("   ✅ 模型加载成功")

        print("✅ 系统初始化完成，准备开始分拣！")

        #主分拣循环
        print("\n🎯 步骤3：开始分拣...")
        print("="*60)

        round_count = 0 #分拣次数
        place_slot_count = {}  # 各类别已成功放置次数，用于轮换主/备用放料槽位
        while round_count < MAX_ROUNDS:
            round_count += 1
            print(f"\n🔄 第 {round_count} 轮分拣")
            print("   📷 打开摄像头...")
            cap = None
            for ii in range(0, 5):
                test_cap = cv.VideoCapture(ii, cv.CAP_V4L2)
                test_cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
                test_cap.set(cv.CAP_PROP_FRAME_WIDTH, 640)
                test_cap.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
                test_cap.set(cv.CAP_PROP_FPS, 15)
                if test_cap.isOpened():
                    for _ in range(5):
                        ret, test_img = test_cap.read()
                    if ret and test_img is not None:
                        cap = test_cap
                        print(f"   ✅ 摄像头 {ii} 打开成功")
                        # 更新视频流初始画面
                        with frame_lock:
                            latest_sorting_frame = test_img.copy()
                        break
                    test_cap.release()
            
            if cap is None:
                print("   ❌ 摄像头打开失败，跳过本轮")
                continue
            
            try:
                #拍照，分析
                print("   📸 拍照并分析...")
                save_path = os.path.join(OUTPUT_DIR, f"round_{round_count:02d}_analyze.jpg")
                img_draw, components = capture_and_analyze(cap, identifier, save_path)
                if not components:
                    print("   ✅ 没有检测到元件，分拣完成！")
                    break
                # 打印所有检测到的元件信息
                print(f"   🎯 检测到 {len(components)} 个元件：")
                for i, comp in enumerate(components):
                    name, x, y, w, h = comp[0], comp[1], comp[2], comp[3], comp[4]
                    print(f"      {i+1}. {name}")
                    print(f"         世界坐标：({x:.5f}, {y:.5f})")
                    print(f"         像素尺寸：{int(w)}x{int(h)}")
                # 按顺序夹取
                print("\n   🤖 开始夹取流程...")
                success_count = 0
                for i, comp in enumerate(components):
                    name, x, y, w, h = comp[0], comp[1], comp[2], comp[3], comp[4]
                    print(f"\n   👉 处理第 {i+1}/{len(components)} 个：{name}")
                    # 智能计算该元件的夹爪角度
                    gripper_open_angle, gripper_close_angle = calculate_gripper_angles(name, w, h)
                    
                    # 检查放置位置（同类多件时在主/备用槽位间轮换）
                    if name not in PLACE_POSITIONS:
                        print(f"      ⚠️  未知元件类型，跳过")
                        continue
                    slots = PLACE_SLOTS.get(name) or [PLACE_POSITIONS[name]]
                    slot_idx = place_slot_count.get(name, 0) % len(slots)
                    place_joints = slots[slot_idx].copy()
                    if len(slots) > 1:
                        print(f"      放料槽位：{slot_idx + 1}/{len(slots)}")

                    # 执行夹取：抓取点默认沿径向向机械臂方向微调 GRASP_TRIM_MM；
                    # 开关类若抬起后读回≈闭合到底（空夹），再内移 RETRY_INWARD_MM 重试一次
                    max_attempts = 2 if GRIPPER_CONFIG.get(name, {}).get("auto_retry") else 1
                    ok = False
                    for attempt in range(max_attempts):
                        trim = GRASP_TRIM_MM + attempt * RETRY_INWARD_MM
                        tx, ty = apply_grasp_trim(x, y, trim)
                        if attempt == 0:
                            print(f"      抓取目标修正：({x:.4f}, {y:.4f}) → ({tx:.4f}, {ty:.4f})（向里 {trim:.1f}mm）")
                        else:
                            print(f"      🔁 第 {attempt+1} 次尝试：累计向里 {trim:.1f}mm，目标 ({tx:.4f}, {ty:.4f})")
                        print("      调用官方运动学解算...")
                        target_joints = kinematic_client.calculate_joints(tx, ty)
                        if not target_joints:
                            print("      ❌ 运动学解算失败，跳过")
                            break
                        ok = grab_component(arm, init_joints, target_joints, place_joints,
                                            gripper_open_angle, gripper_close_angle, cls_name=name)
                        if ok:
                            break
                    if ok:
                        success_count += 1
                        place_slot_count[name] = place_slot_count.get(name, 0) + 1
                
                print(f"\n   📊 本轮分拣完成：成功 {success_count}/{len(components)} 个")
                
                #回到初始位置
                print(f"\n   🔙 回到初始位置，准备下一轮...")
                arm.Arm_serial_servo_write6_array(init_joints, MOVE_SPEED)
                sleep(2.5)
            
            finally:
                #每一轮用完都释放摄像头资源
                if cap is not None:
                    cap.release()
                    print("   📷 摄像头已释放")
                sleep(1)
        if round_count >= MAX_ROUNDS:
            print(f"\n⚠️  已达到最大循环次数 ({MAX_ROUNDS})，程序结束")
    
    except KeyboardInterrupt:
        print("\n👋 收到 Ctrl+C，用户主动退出程序")
    except Exception as e:
        print(f"\n❌ 程序发生严重错误：{e}")
        import traceback
        traceback.print_exc()
    finally:
        if rclpy.ok():
            kinematic_client.destroy_node()
            rclpy.shutdown()
        if 'arm' in locals() and init_joints is not None:
            try:
                print("\n🔧 机械臂回到安全位置...")
                arm.Arm_serial_servo_write6_array(init_joints, MOVE_SPEED)
                arm.Arm_serial_servo_write(6, GRIPPER_FULL_OPEN, MOVE_SPEED//2)
                sleep(2.5)
            except:
                pass
        
        print("\n✅ 程序正常结束")

if __name__ == "__main__":
    main()
