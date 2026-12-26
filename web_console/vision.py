"""电子元件识别封装

直接复用主程序已有的 ComponentIdentify（YOLOv5s OM 模型 + config/calibration.json 单应标定），
不重复实现推理与像素→世界坐标换算；输入为网页控制台实时摄像头流的最新 JPEG 帧。
"""

import importlib
import os
import sys
import threading

import robot
from grasp_flow import CLASS_LABELS


class ComponentDetector:
    """线程安全的元件检测器（模型首次检测时懒加载，避免拖慢网页启动）"""

    def __init__(self):
        self._lock = threading.Lock()
        self._identifier = None
        self._calib_mtime = 0.0

    def _ensure(self):
        if self._identifier is not None:
            return self._identifier
        root = robot.PROJECT_ROOT
        if root not in sys.path:
            sys.path.insert(0, root)
        mod = importlib.import_module("dofbot_component_sorting.utils.component_identify")
        self._identifier = mod.ComponentIdentify(test_mode=False)
        return self._identifier

    def _refresh_calibration(self, identifier):
        """标定矩阵文件更新后自动重新加载，保证网页重新拟合标定后识别坐标立即生效"""
        try:
            mtime = os.path.getmtime(robot.CALIB_PATH)
        except OSError:
            mtime = 0.0
        if mtime != self._calib_mtime:
            try:
                identifier._load_calibration()
            except Exception:  # noqa: BLE001
                pass
            self._calib_mtime = mtime

    def detect_jpeg(self, jpg_bytes):
        """对最新摄像头 JPEG 帧做识别，返回按画面从左到右编号（1~6）的元件列表"""
        import cv2
        import numpy as np

        frame = cv2.imdecode(np.frombuffer(jpg_bytes, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError("无法解码摄像头画面")
        if frame.shape[1] != 640 or frame.shape[0] != 480:
            frame = cv2.resize(frame, (640, 480))

        with self._lock:
            identifier = self._ensure()
            self._refresh_calibration(identifier)
            try:
                _drawed, comps = identifier.get_pos(frame)
            except Exception as e:  # noqa: BLE001
                raise RuntimeError("模型推理失败：%s" % e)

        # get_pos 返回 (类别名, x, y, w, h, cx, cy)，其中 x,y 已由单应标定转成机械臂世界坐标（米）
        comps = sorted(comps, key=lambda c: (c[5], c[6]))[:6]
        targets = []
        for idx, comp in enumerate(comps):
            name, x, y, w, h, cx, cy = comp
            cls_label = CLASS_LABELS.get(name, name)
            targets.append({
                "id": idx + 1,
                "label": "目标 %d" % (idx + 1),
                "class": name,
                "class_label": cls_label,
                "x": round(float(x), 5),
                "y": round(float(y), 5),
                "w_px": round(float(w), 1),
                "h_px": round(float(h), 1),
                "cx": int(cx),
                "cy": int(cy),
                "bbox": [
                    int(round(cx - w / 2.0)),
                    int(round(cy - h / 2.0)),
                    int(round(cx + w / 2.0)),
                    int(round(cy + h / 2.0)),
                ],
                "place_class": name,
                "place_label": cls_label + "放料位",
            })
        return targets
