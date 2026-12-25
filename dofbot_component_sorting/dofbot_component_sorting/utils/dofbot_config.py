# !/usr/bin/env python
# coding: utf-8

import Arm_Lib
import cv2 as cv
import numpy as np

#本文件负责图像透视变换与关节角度转换

class ArmCalibration:
    def __init__(self):
        self.image = None
        self.threshold_num = 130
        self.xy = [90, 135]
        self.arm = Arm_Lib.Arm_Device()
        self.data_collect = True
        self.use_other_cam = False

    def calibration_map(self, image, xy=None, threshold_num=130):
        """视觉标定映射"""
        #设置关节初始角度
        if xy is not None:
            self.xy = xy
        joints_init = [self.xy[0], self.xy[1], 0, 0, 90, 0]
        self.arm.Arm_serial_servo_write6_array(joints_init, 500)
        #对图像做形态学处理提取轮廓，并计算中心点
        self.image = image
        self.threshold_num = threshold_num
        dp = []
        h, w = self.image.shape[:2]
        contours = self.morphological_processing()
        for i, c in enumerate(contours):
            area = cv.contourArea(c)
            low_bound = None
            high_bound = None
            if self.use_other_cam:
                low_bound = h * w / 2 - 40000
            else:
                low_bound = h * w / 2
            high_bound = h * w

            if low_bound < area < high_bound:
                mm = cv.moments(c)
                if mm["m00"] == 0:
                    continue
                cx = mm["m10"] / mm["m00"]
                cy = mm["m01"] / mm["m00"]
                cv.drawContours(self.image, contours, i, (255, 255, 0), 2)
                dp = np.squeeze(cv.approxPolyDP(c, 100, True))
                if not self.data_collect:
                    cv.circle(self.image, (np.int_(cx), np.int_(cy)), 5, (0, 0, 255), -1)
        return dp, self.image

    def morphological_processing(self):
        """图像预处理"""
        #灰度化、高斯模糊、二值化、开运算、轮廓提取
        gray = cv.cvtColor(self.image, cv.COLOR_BGR2GRAY)
        gray = cv.GaussianBlur(gray, (5, 5), 1)
        _, threshold = cv.threshold(gray, self.threshold_num, 255, cv.THRESH_BINARY)
        kernel = np.ones((3, 3), np.uint8)
        if self.use_other_cam:
            blur = cv.morphologyEx(threshold, cv.MORPH_OPEN, kernel, iterations=8)
        else:
            blur = cv.morphologyEx(threshold, cv.MORPH_OPEN, kernel, iterations=4)
        mode = cv.RETR_EXTERNAL
        method = cv.CHAIN_APPROX_NONE
        contours, _ = cv.findContours(blur, mode, method)
        return contours

    def perspective_transform(self, dp, image):
        """
        透视变换：校验输入、顶点排序、生成变换矩阵、异常处理
        """
        if image is None:
            return image
        if dp is None:
            return image
        if not hasattr(dp, '__len__'):
            return image
        if len(dp) != 4:
            return image
        try:
            dp_np = np.array(dp, dtype=np.float32)
            
            if dp_np.ndim == 1:
                if len(dp_np) == 8:
                    dp_np = dp_np.reshape(4, 2)
                else:
                    return image
            elif dp_np.ndim == 3:
                dp_np = dp_np.squeeze()
            
            if dp_np.shape != (4, 2):
                return image

            sum_xy = np.sum(dp_np, axis=1)
            upper_left = dp_np[np.argmin(sum_xy)]
            lower_right = dp_np[np.argmax(sum_xy)]
            
            diff_xy = np.diff(dp_np, axis=1)
            upper_right = dp_np[np.argmin(diff_xy)]
            lower_left = dp_np[np.argmax(diff_xy)]

            pts1 = np.float32([upper_left, lower_left, lower_right, upper_right])
            pts2 = np.float32([[0, 0], [0, 480], [640, 480], [640, 0]])
            
            M = cv.getPerspectiveTransform(pts1, pts2)
            Transform_img = cv.warpPerspective(image, M, (640, 480))
            return Transform_img
            
        except Exception as e:
            print("透视变换失败，返回原图。");
            return image
    def get_joint_from_pixel(self, x, y, xy, thresh):
        """
        像素坐标->关节角度
        xy: 标定的中心关节角度 [joint1,joint2]
        返回：[joint1,joint2]
        """
        dx = x - 320  
        dy = y - 240  

        joint1 = xy[0] + dx / thresh
        joint2 = xy[1] + dy / thresh

        joint1 = max(0, min(180, joint1))
        joint2 = max(0, min(180, joint2))

        return [int(joint1), int(joint2)]


def write_XYT(wf_path, joints, thresh):
    with open(wf_path, "w") as wf:
        wf.write(f"joint1={joints[0]}\n")
        wf.write(f"joint2={joints[1]}\n")
        wf.write(f"joint3={joints[2]}\n")
        wf.write(f"joint4={joints[3]}\n")
        wf.write(f"joint5={joints[4]}\n")
        wf.write(f"joint6={joints[5]}\n")
        wf.write(f"thresh={thresh}\n")
        wf.flush()


def read_XYT(rf_path):
    dict_data = {}
    try:
        print("尝试打开rf_path...");
        with open(rf_path, "r") as rf:
            print("尝试读取XYT...");
            for line in rf.readlines():
                line = line.strip()
                if not line:
                    continue
                index = line.find("=")
                if index == -1:
                    continue
                key = line[:index]
                value = line[index + 1:]
                dict_data[key] = value
                print(line[:index]+":"+line[index + 1:]);
    except:
        pass
    
    joints = []
    try:
        print("读取到的关节：")
        for i in range(1, 7):
            print(int(float(dict_data[f"joint{i}"])));
            joints.append(int(float(dict_data[f"joint{i}"])))
    except KeyError:
        print("读取关节错误！")
        try:
            joints = [
                int(dict_data.get("x", 90)),
                int(dict_data.get("y", 135)),
                0, 0, 90, 30
            ]
        except:
            joints = [90, 135, 0, 0, 90, 30]
    
    try:
        thresh = int(dict_data.get("thresh", 140))
    except:
        thresh = 140
    
    return joints, thresh
