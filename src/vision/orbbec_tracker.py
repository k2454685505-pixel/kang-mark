from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

try:
    from pyorbbecsdk import Pipeline, Config, OBSensorType  # type: ignore
except ImportError:  # pragma: no cover
    Pipeline = None
    Config = None
    OBSensorType = None


@dataclass(slots=True)
class Detection3D:
    xyz_camera: np.ndarray
    timestamp: float


class OrbbecCenterObjectTracker:
    """
    获取画面视觉中心目标的3D坐标。

    - 实机模式: 使用 ORBBEC 深度流在中心像素反投影得到 3D 点。
    - 演示模式: 若 SDK 不可用，输出一个可平滑跟踪的模拟目标轨迹。
    """

    def __init__(self) -> None:
        self._mock_mode = Pipeline is None
        self._start_time = time.time()
        self._pipeline = None

        if not self._mock_mode:
            self._pipeline = Pipeline()
            config = Config()
            profile_list = self._pipeline.get_stream_profile_list(OBSensorType.DEPTH_SENSOR)
            depth_profile = profile_list.get_default_video_stream_profile()
            config.enable_stream(depth_profile)
            self._pipeline.start(config)

    def close(self) -> None:
        if self._pipeline is not None:
            self._pipeline.stop()

    def detect_center_object_3d(self) -> Detection3D | None:
        if self._mock_mode:
            t = time.time() - self._start_time
            xyz = np.array(
                [0.30 + 0.05 * np.sin(t), -0.10 + 0.03 * np.cos(0.7 * t), 0.25 + 0.02 * np.sin(0.4 * t)],
                dtype=float,
            )
            return Detection3D(xyz_camera=xyz, timestamp=time.time())

        frames = self._pipeline.wait_for_frames(100)
        if frames is None:
            return None

        depth_frame = frames.get_depth_frame()
        if depth_frame is None:
            return None

        w = depth_frame.get_width()
        h = depth_frame.get_height()
        cx, cy = w // 2, h // 2

        depth_mm = depth_frame.get_distance(cx, cy)
        if depth_mm <= 0:
            return None

        intr = depth_frame.get_video_stream_profile().get_intrinsic()
        z = depth_mm / 1000.0
        x = (cx - intr.cx) * z / intr.fx
        y = (cy - intr.cy) * z / intr.fy

        return Detection3D(xyz_camera=np.array([x, y, z], dtype=float), timestamp=time.time())
