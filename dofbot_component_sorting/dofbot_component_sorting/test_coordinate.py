#!/usr/bin/env python3
# coding: utf-8
"""
坐标测试脚本（无GUI版）：
1. 每隔3秒自动拍一张照
2. 分析元件坐标并打印
3. 保存图片到 output 目录
4. 你手动控制机械臂到对应位置，记下角度
"""
import os
import sys
import cv2 as cv
import numpy as np
from time import sleep, time

PROJECT_ROOT = "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting"
OUTPUT_DIR = os.path.join(PROJECT_ROOT, "dofbot_component_sorting", "output")
sys.path.insert(0, PROJECT_ROOT)
os.makedirs(OUTPUT_DIR, exist_ok=True)

from dofbot_component_sorting.utils import ComponentIdentify, read_XYT

# 读取标定参数
XYT_path = os.path.join(PROJECT_ROOT, "config", "XYT_config.txt")
init_joints, threshold = read_XYT(XYT_path)
print(f"✅ 标定参数：")
print(f"   初始关节：{init_joints}")
print(f"   阈值：{threshold}")

# 初始化模型
print("\n🔧 正在加载模型...")
identifier = ComponentIdentify(test_mode=False)
print("✅ 模型加载成功")

# 打开摄像头
print("\n📷 正在打开摄像头...")
cap = None
for ii in range(0, 5):
    test_cap = cv.VideoCapture(ii)
    if test_cap.isOpened():
        ret, test_img = test_cap.read()
        if ret and test_img is not None:
            cap = test_cap
            print(f"✅ 摄像头 {ii} 打开成功")
            break
        test_cap.release()

if cap is None:
    print("❌ 所有摄像头都无法打开")
    sys.exit(1)

cap.set(cv.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv.CAP_PROP_FRAME_HEIGHT, 480)

# ====================== 主循环 ======================
print("\n" + "="*60)
print("📋 调试步骤：")
print("1. 把元件放在【画面正中心】，等程序拍照")
print("2. 看终端打印的 归一化(x,y)")
print("3. 手动控制机械臂到元件正上方，记下 关节1,关节2")
print("4. 把元件放在【画面左上角】，重复步骤1-3")
print("5. 把元件放在【画面右下角】，重复步骤1-3")
print("6. 把这三组数据告诉我，我给你写正确的公式")
print("\n💡 提示：")
print("   - 程序每隔3秒自动拍一张照")
print("   - 图片保存在 output 目录")
print("   - 按 Ctrl+C 退出")
print("="*60)

frame_count = 0
last_save_time = 0

try:
    while cap.isOpened():
        ret, img = cap.read()
        if not ret:
            sleep(0.1)
            continue
        
        img = cv.resize(img, (640, 480))
        current_time = time()
        
        # 每隔3秒分析一次
        if current_time - last_save_time > 3:
            frame_count += 1
            last_save_time = current_time
            
            # 推理
            img_draw, components = identifier.get_pos(img)
            
            # 画参考线
            cv.line(img_draw, (320, 0), (320, 480), (255, 0, 0), 2)  # 垂直中线
            cv.line(img_draw, (0, 240), (640, 240), (255, 0, 0), 2)  # 水平中线
            cv.circle(img_draw, (320, 240), 10, (0, 0, 255), -1)  # 中心点
            
            # 保存图片
            save_path = os.path.join(OUTPUT_DIR, f"coord_test_{frame_count:03d}.jpg")
            cv.imwrite(save_path, img_draw)
            
            # 打印坐标
            print(f"\n📸 第 {frame_count} 张照片已保存：{save_path}")
            if components:
                print("🎯 检测到元件：")
                for i, (name, x, y, w, h) in enumerate(components):
                    # 反推像素坐标
                    cx_pixel = 320 + x * 4000
                    cy_pixel = 480 - ((y - 0.19) / 0.8 * 3000)
                    
                    # 当前公式的关节角度
                    joint1_current = init_joints[0] + x * threshold
                    joint2_current = init_joints[1] + y * threshold
                    
                    print(f"  {i+1}. {name}")
                    print(f"     归一化坐标：x={x:.5f}, y={y:.5f}")
                    print(f"     像素坐标：cx={cx_pixel:.1f}, cy={cy_pixel:.1f}")
                    print(f"     ❌ 当前错误公式：joint1={joint1_current:.1f}, joint2={joint2_current:.1f}")
                    print(f"     💡 请手动控制机械臂到这里，告诉我正确的 joint1,joint2")
            else:
                print("   未检测到元件")
        
        sleep(0.1)

except KeyboardInterrupt:
    print("\n👋 退出程序")
finally:
    cap.release()
    print(f"\n✅ 所有图片保存在：{OUTPUT_DIR}")
    print("   请把这三组数据告诉我：")
    print("   1. 画面正中心：(x, y) → (joint1, joint2)")
    print("   2. 画面左上角：(x, y) → (joint1, joint2)")
    print("   3. 画面右下角：(x, y) → (joint1, joint2)")
