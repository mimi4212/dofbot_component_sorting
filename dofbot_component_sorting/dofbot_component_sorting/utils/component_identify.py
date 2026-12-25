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
        if not test_mode:
            from ais_bench.infer.interface import InferSession
            self.model = InferSession(0, "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/model/yolov5s_component.om")
        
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
        if len(pred) > 0:
            for det in pred:
                # det格式：[x1, y1, x2, y2, conf, class_id]
                x1, y1, x2, y2, conf, cls_id = det
                if conf < self.cfg["conf_thres"]:
                    continue
                # 计算中心点
                cx = int((x1 + x2) / 2)
                cy = int((y1 + y2) / 2)
                # 计算宽高（像素）
                w = abs(x2 - x1)
                h = abs(y2 - y1)
                # 转换为机械臂坐标（和原来一样）
                x = round(((cx - 320) / 4000), 5)
                y = round(((480 - cy) / 3000) * 0.8 + 0.19, 5)
                # 存入列表
                components.append((names[int(cls_id)], x, y, w, h,cx,cy))
        return drawed_res, components
