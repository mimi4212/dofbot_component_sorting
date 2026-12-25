import cv2 as cv
import os
import time

print("="*60)
print("📷 Atlas 200I DK A2 摄像头专用测试")
print("="*60)

# 先清理资源
os.system("sudo fuser -k /dev/video* 2>/dev/null")
time.sleep(2)

# 尝试所有可能的摄像头索引和后端
backends = [cv.CAP_V4L2, cv.CAP_ANY]
indices = [0, 1, 2, 3, 4]

for backend in backends:
    for idx in indices:
        print(f"\n尝试打开摄像头 {idx}，后端：{backend}")
        cap = cv.VideoCapture(idx, backend)
        
        # 关键：设置缓冲区大小为1，解决超时问题
        cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
        cap.set(cv.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv.CAP_PROP_FPS, 15)  # 降低帧率，提高稳定性
        
        if cap.isOpened():
            print(f"✅ 摄像头 {idx} 打开成功！")
            
            # 尝试读取10帧
            for i in range(10):
                ret, img = cap.read()
                if ret:
                    print(f"   第 {i+1} 帧读取成功，尺寸：{img.shape}")
                    cv.imwrite(f"test_camera_{idx}.jpg", img)
                    print(f"   已保存测试图片：test_camera_{idx}.jpg")
                    cap.release()
                    print("\n✅ 摄像头测试成功！")
                    exit(0)
                else:
                    print(f"   第 {i+1} 帧读取失败，重试...")
                    time.sleep(0.5)
            
            cap.release()
        else:
            print(f"❌ 摄像头 {idx} 打开失败")

print("\n❌ 所有摄像头都无法打开")
