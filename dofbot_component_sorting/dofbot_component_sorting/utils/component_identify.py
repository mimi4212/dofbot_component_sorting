import os
import json
import cv2 as cv
import numpy as np
from .npu_utils import infer_image
from .dofbot_config import ArmCalibration
#电子元件识别
class ComponentIdentify:
    def __init__(self, test_mode=False):
        # 参数
        self.cfg = {
            "conf_thres": 0.4,  # 检测阈值
            "iou_thres": 0.45,   # NMS阈值
            "input_shape": [640, 640],
        }
        self.labels_dict = self._load_labels("/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/model/component_names.txt")
        # 像素 -> 世界坐标的单应矩阵（config/calibration.json，由网页控制台标定点拟合生成）
        self.project_root = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
        self.calib_path = os.path.join(self.project_root, "config", "calibration.json")
        self._H = None
        self._load_calibration()
        if not test_mode:
            from ais_bench.infer.interface import InferSession
            self.model = InferSession(0, "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/model/yolov5s_component.om")
        
    def _load_calibration(self):
        """加载像素->世界坐标单应矩阵；没有标定文件时退回旧的线性近似公式"""
        try:
            with open(self.calib_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            H = np.array(data["H"], dtype=np.float64)
            if H.shape != (3, 3):
                raise ValueError("H 矩阵形状不是 3x3")
            self._H = H
            print(f"✅ 已加载相机标定：{self.calib_path}（{data.get('n', '?')} 点，RMSE {data.get('rmse_mm', 0):.2f} mm）")
        except Exception as e:
            self._H = None
            print(f"⚠️ 未加载到相机标定（{e}），将退回旧线性公式，精度较差")

    def pixel_to_world(self, u, v):
        """像素坐标 (u, v) -> 台面世界坐标 (x, y)，单位米"""
        if self._H is not None:
            H = self._H
            w = H[2, 0] * u + H[2, 1] * v + H[2, 2]
            if abs(w) > 1e-9:
                x = (H[0, 0] * u + H[0, 1] * v + H[0, 2]) / w
                y = (H[1, 0] * u + H[1, 1] * v + H[1, 2]) / w
                return float(x), float(y)
        # 兜底：旧的线性近似公式（误差很大，仅保证无标定时仍能运行）
        return (u - 320) / 4000.0, ((480 - v) / 3000.0) * 0.8 + 0.19
        
    def _load_labels(self, path):
        """加载标签"""
        labels=[]
        try:
            with open(path, "r") as f:
                for line in f.readlines():
                    line = line.strip()
                    if line:  # 如果不是空行
                        labels.append(line)
            print(f"标签读取成功：{labels}")
        except Exception as e:
            print(f"标签读取失败：{e}")
            labels=["battery","switch1","switch2","cement_resistor","capacitor","relay"]
        return {i: label for i, label in enumerate(labels)}
    
    def get_pos(self, img):
        """
        识别电子元件并返回坐标和尺寸
        in：摄像头图像
        out：画了框的图像 + 元件列表 [(元件名, cx, cy, w, h)]
        """
        #推理
        pred, names, drawed_res = infer_image(img, self.model, self.labels_dict, self.cfg)
        #解析坐标和尺寸
        components = []
        # 按置信度从高到低处理，并做跨类别重叠去重（同一元件被识别成两个类别时只保留置信度高的）
        dets = sorted(
            [d for d in pred if d[4] >= self.cfg["conf_thres"]],
            key=lambda d: float(d[4]),
            reverse=True,
        )
        kept_boxes = []
        for det in dets:
            # det格式：[x1, y1, x2, y2, conf, class_id]
            x1, y1, x2, y2, conf, cls_id = det
            # 与已保留的框比较 IoU，重叠过大视为同一元件，跳过
            duplicate = False
            for kx1, ky1, kx2, ky2 in kept_boxes:
                ix1, iy1 = max(x1, kx1), max(y1, ky1)
                ix2, iy2 = min(x2, kx2), min(y2, ky2)
                inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
                area1 = max(0.0, (x2 - x1) * (y2 - y1))
                area2 = max(0.0, (kx2 - kx1) * (ky2 - ky1))
                union = area1 + area2 - inter
                if union > 0 and inter / union > 0.6:
                    duplicate = True
                    break
            if duplicate:
                print(f"⚠️ 跳过重叠的重复检测：{names[int(cls_id)]} ({float(conf):.2f})")
                continue
            kept_boxes.append((x1, y1, x2, y2))
            # 计算中心点
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)
            # 计算宽高（像素）
            w = abs(x2 - x1)
            h = abs(y2 - y1)
            # 转换为机械臂坐标（仿射/单应标定，未标定时退回旧公式）
            wx, wy = self.pixel_to_world(cx, cy)
            x = round(wx, 5)
            y = round(wy, 5)
            # 工作区合理性过滤：防止画面边缘误检/外推异常导致机械臂乱跑
            if not (-0.12 <= x <= 0.12 and 0.20 <= y <= 0.36):
                print(f"⚠️ 忽略工作区外的检测：{names[int(cls_id)]} ({x:.3f}, {y:.3f})")
                continue
            # 存入列表
            components.append((names[int(cls_id)], x, y, w, h, cx, cy))
        return drawed_res, components
