#!/usr/bin/env python3
# coding: utf-8

import os
import sys
import cv2 as cv
import numpy as np
import time
from time import sleep

PROJECT_ROOT = "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting"
OUTPUT_DIR = os.path.join(PROJECT_ROOT, "dofbot_component_sorting", "output")
sys.path.insert(0, PROJECT_ROOT)

os.makedirs(OUTPUT_DIR, exist_ok=True)

print(f"✅ 项目根目录：{PROJECT_ROOT}")
print(f"✅ 图片保存目录：{OUTPUT_DIR}")

try:
    from dofbot_component_sorting.utils import ComponentIdentify
    print("✅ 成功导入 ComponentIdentify")
except Exception as e:
    print(f"❌ 导入工具失败：{e}")
    import traceback
    traceback.print_exc()
    sys.exit(1)

def main():
    print("="*60)
    print("🚀 模型推理测试程序启动（保存图片模式）")
    print("="*60)
    print("\n🔧 步骤1：初始化 ComponentIdentify...")
    try:
        identifier = ComponentIdentify(test_mode=False)
        print("✅ ComponentIdentify 初始化成功")
    except Exception as e:
        print(f"❌ 初始化失败：{e}")
        import traceback
        traceback.print_exc()
        return
    
    print("\n📷 步骤2：打开摄像头...")
    cap = None
    for ii in range(0, 5):
        print(f"   尝试打开摄像头 {ii} ...")
        test_cap = cv.VideoCapture(ii)
        if test_cap.isOpened():
            # 测试读取一帧
            ret, test_img = test_cap.read()
            if ret and test_img is not None:
                cap = test_cap
                print(f"   ✅ 摄像头 {ii} 打开成功！")
                break
            else:
                test_cap.release()
    
    if cap is None:
        print("❌ 所有摄像头都无法打开！")
        return
    
    # 设置分辨率
    cap.set(cv.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
    print("✅ 摄像头初始化完成")

    # ---------------------- 3.3 推理循环 ----------------------
    print("\n🎯 步骤3：开始推理...")
    print("   提示：")
    print(f"   - 每隔 2 秒保存一张图片到：{OUTPUT_DIR}")
    print("   - 按 Ctrl+C 退出程序")
    print("="*60)

    frame_count = 0
    save_interval = 2  # 每2秒保存一张
    last_save_time = 0
    
    try:
        while cap.isOpened():
            ret, img = cap.read()
            if not ret or img is None:
                print("   ⚠️  读取画面失败，重试中...")
                sleep(0.2)
                continue

            # 调整大小
            img = cv.resize(img, (640, 480))
            frame_count += 1
            current_time = time.time()

            # ---------------------- 推理 ----------------------
            try:
                # 【关键】直接用 ComponentIdentify 的 get_pos 方法
                img_draw, msg = identifier.get_pos(img)
                
                # 在画面上画提示
                cv.putText(img_draw, f"Frame: {frame_count}", (10, 30), 
                           cv.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
                
                # 打印检测到的元件
                if msg:
                    print(f"   🎯 检测到元件：{msg}")

            except Exception as e:
                print(f"   ⚠️  推理出错：{e}")
                import traceback
                traceback.print_exc()
                img_draw = img.copy()
                cv.putText(img_draw, "Inference Error", (10, 30), 
                           cv.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            # ---------------------- 定期保存图片 ----------------------
            if current_time - last_save_time > save_interval:
                save_path = os.path.join(OUTPUT_DIR, f"inference_{frame_count:06d}.jpg")
                cv.imwrite(save_path, img_draw)
                print(f"   📸 已保存图片：{save_path}")
                last_save_time = current_time

            sleep(0.1)

    except KeyboardInterrupt:
        print("\n👋 收到 Ctrl+C，退出程序")
    except Exception as e:
        print(f"\n❌ 程序出错：{e}")
        import traceback
        traceback.print_exc()
    finally:
        cap.release()
        print("\n✅ 程序结束")
        print(f"💡 所有图片保存在：{OUTPUT_DIR}")
        print("   你可以用xftp把图片拖到桌面查看")

if __name__ == "__main__":
    main()
