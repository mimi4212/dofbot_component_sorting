#!/usr/bin/env python3
# coding: utf-8
"""
电子元件分拣主程序 - 测试版
"""

import os
import sys
import cv2 as cv
import numpy as np
from time import sleep

# 添加项目路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
sys.path.insert(0, project_root)

from dofbot_component_sorting.utils import ArmCalibration, read_XYT

def main(args=None):
    print("🚀 电子元件分拣主程序 - 测试版启动...")
    print("current_dir:"+current_dir+"\n")
    print("project_root:"+project_root+"\n")
    # ====================== 1. 路径配置 ======================
    config_dir = os.path.join(project_root, "config")
    xyt_path = os.path.join(config_dir, "XYT_config.txt")
    dp_path = os.path.join(config_dir, "dp.bin")
    print("config_dir:"+config_dir+"\n")
    print("xyt_path:"+xyt_path+"\n")
    print("dp_path:"+dp_path+"\n")
    # ====================== 2. 读取标定参数 ======================
    print("📖 读取标定参数...")
    try:
        xy, thresh = read_XYT(xyt_path)
        print(f"✅ 读取成功：xy={xy}, thresh={thresh}")
    except Exception as e:
        print(f"❌ 读取失败：{e}，使用默认值")
        xy = [92, 128, 0, 0, 90, 30]
        thresh = 140
    
    # ====================== 3. 读取透视变换参数 ======================
    print("📖 读取透视变换参数...")
    try:
        dp = np.fromfile(dp_path, dtype=np.float64)
        dp = dp.reshape(4, 2)
        print(f"✅ 读取成功：dp=\n{dp}")
    except Exception as e:
        print(f"❌ 读取失败：{e}，使用模拟值")
        dp = np.array([[86, 31], [18, 426], [609, 427], [537, 31]], dtype=np.float32)
    
    # ====================== 4. 初始化工具类 ======================
    print("🔧 初始化工具类...")
    calib = ArmCalibration()
    
    # ====================== 5. 打开摄像头 ======================
    print("📷 打开摄像头...")
    for vc in range(0,5):
        capture = cv.VideoCapture(vc)
        if not capture.isOpened():
            print(f"尝试打开摄像头{vc}...")
        else:
            print(f"打开摄像头{vc}成功！")
            break
    
    # ====================== 6. 循环读取画面 ======================
    frame_count=0
    save_interval=30
    output_dir = os.path.join(project_root, "output")
    try :
        while capture.isOpened():
            # 读取一帧
            ret, img = capture.read()
            if not ret:
                print("❌ 读取画面失败！")
                sleep(0.1)
                continue
            frame_count+=1
        
        # 统一图像大小
            img = cv.resize(img, (640, 480))
        
        # 执行透视变换
            transformed_img = calib.perspective_transform(dp, img)
        
        # 拼接画面（原图+透视变换后）
            combined_img = np.hstack((img, transformed_img))
        
        # 显示画面
            if frame_count % save_interval == 0:
                save_path = os.path.join(output_dir, f"frame_{frame_count:06d}.jpg")
                cv.imwrite(save_path, combined_img)
                print(f"📸 第 {frame_count} 帧：已保存到 {save_path}")
            
            # 短暂休眠，降低CPU占用
            sleep(0.03)
    except KeyboardInterrupt:
        print("\n👋 收到 Ctrl+C，退出程序...")
    # ====================== 7. 释放资源 ======================
    capture.release()
    print("✅ 程序结束。")
    print(f"📂 图片保存在：{output_dir}")

if __name__ == "__main__":
    main()
