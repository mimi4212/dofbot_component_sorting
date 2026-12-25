#!/usr/bin/env python3
# coding: utf-8
"""
一键测试所有工具类
测试顺序：
1. 测试文件读写 (write_XYT/read_XYT)
2. 测试机械臂标定类 (ArmCalibration)
3. 测试透视变换
4. 测试电子元件识别 (ComponentIdentify)
"""

import os
import sys
import cv2 as cv
import numpy as np

# 添加项目路径到Python路径
current_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(current_dir)
sys.path.insert(0, project_root)

from dofbot_component_sorting.utils import (
    ArmCalibration, write_XYT, read_XYT, ComponentIdentify
)

def test_1_file_io():
    """测试1：文件读写 (write_XYT/read_XYT)"""
    print("\n" + "="*50)
    print("🧪 测试1：文件读写 (write_XYT/read_XYT)")
    print("="*50)
    
    print("current_dir:"+current_dir)
    print("project_root:"+project_root)


    # 测试路径
    test_config_path = os.path.join(project_root, "config", "test_XYT.txt")
    
    # 1. 写入测试数据
    test_joints = [93, 128, 0, 0, 90, 30]
    test_thresh = 140
    try:
        write_XYT(test_config_path, test_joints, test_thresh)
        print(f"✅ write_XYT 成功：写入 {test_config_path}")
    except Exception as e:
        print(f"❌ write_XYT 失败：{e}")
        return False
    
    # 2. 读取测试数据
    try:
        joints, thresh = read_XYT(test_config_path)
        print(f"✅ read_XYT 成功：读取到 joints={joints}, thresh={thresh}")
        
        # 3. 验证数据是否正确
        if joints == test_joints and thresh == test_thresh:
            print("✅ 数据验证成功：写入和读取一致")
            return True
        else:
            print(f"❌ 数据验证失败：期望 joints={test_joints}, thresh={test_thresh}，实际 joints={joints}, thresh={thresh}")
            return False
    except Exception as e:
        print(f"❌ read_XYT 失败：{e}")
        return False

def test_2_arm_calibration():
    """测试2：机械臂标定类 (ArmCalibration)"""
    print("\n" + "="*50)
    print("🧪 测试2：机械臂标定类 (ArmCalibration)")
    print("="*50)
    
    try:
        # 1. 初始化标定类
        calib = ArmCalibration()
        print("✅ ArmCalibration 初始化成功")
        
        # 2. 测试形态学处理（用一张纯黑图模拟）
        calib.image = np.zeros((480, 640, 3), dtype=np.uint8)
        calib.threshold_num = 130
        contours = calib.morphological_processing()
        print(f"✅ morphological_processing 成功：检测到 {len(contours)} 个轮廓")
        
        return True
    except Exception as e:
        print(f"❌ ArmCalibration 测试失败：{e}")
        return False

def test_3_perspective_transform():
    """测试3：透视变换"""
    print("\n" + "="*50)
    print("🧪 测试3：透视变换")
    print("="*50)
    
    try:
        # 1. 初始化标定类
        calib = ArmCalibration()
        
        # 2. 模拟4个角点（dp.bin的数据）
        dp = np.array([[86, 31], [18, 426], [609, 427], [537, 31]], dtype=np.float32)
        
        # 3. 生成一张测试图（画个矩形）
        test_img = np.zeros((480, 640, 3), dtype=np.uint8)
        cv.rectangle(test_img, (86, 31), (609, 427), (0, 255, 0), 2)
        
        # 4. 执行透视变换
        transformed_img = calib.perspective_transform(dp, test_img)
        
        # 5. 验证输出
        if transformed_img is not None and transformed_img.shape == (480, 640, 3):
            print("✅ perspective_transform 成功：输出图像形状正确")
            return True
        else:
            print("❌ perspective_transform 失败：输出图像为空或形状错误")
            return False
    except Exception as e:
        print(f"❌ 透视变换测试失败：{e}")
        return False

def test_4_component_identify():
    """测试4：电子元件识别 (ComponentIdentify)"""
    print("\n" + "="*50)
    print("🧪 测试4：电子元件识别 (ComponentIdentify) - 测试模式（不加载模型）")
    print("="*50)
    
    try:
        # 1. 初始化识别类（test_mode=True，不加载模型）
        identifier = ComponentIdentify(test_mode=True)
        print("✅ ComponentIdentify 初始化成功（测试模式）")
        
        # 2. 测试标签加载
        if identifier.labels_dict:
            print(f"✅ 标签加载成功：{identifier.labels_dict}")
            return True
        else:
            print("❌ 标签加载失败：labels_dict为空")
            return False
    except Exception as e:
        print(f"❌ ComponentIdentify 测试失败：{e}")
        return False

def main():
    print("🚀 开始测试所有工具类...")
    
    # 测试结果统计
    results = {}
    
    # 逐个测试
    results["文件读写"] = test_1_file_io()
    results["机械臂标定类"] = test_2_arm_calibration()
    results["透视变换"] = test_3_perspective_transform()
    results["电子元件识别"] = test_4_component_identify()
    
    # 打印最终结果
    print("\n" + "="*50)
    print("📊 测试结果汇总")
    print("="*50)
    for test_name, result in results.items():
        status = "✅ 通过" if result else "❌ 失败"
        print(f"{test_name}: {status}")
    
    # 统计通过率
    pass_count = sum(results.values())
    total_count = len(results)
    print(f"\n🎉 通过率：{pass_count}/{total_count}")
    
    if pass_count == total_count:
        print("✅ 所有工具类测试通过！可以进行主程序测试。")
    else:
        print("❌ 部分测试失败，请检查错误信息。")

if __name__ == "__main__":
    main()
