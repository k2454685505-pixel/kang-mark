from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np
import yaml


Axis = Literal["+x", "-x", "+y", "-y", "+z", "-z"]


@dataclass(slots=True)
class RuntimeConfig:
    camera_to_base: np.ndarray
    backward_offset_m: float
    backward_axis_in_base: Axis
    loop_hz: int
    ur3_ip: str
    rtde_frequency: int
    smoothing_alpha: float


_AXIS_MAP = {
    "+x": np.array([1.0, 0.0, 0.0]),
    "-x": np.array([-1.0, 0.0, 0.0]),
    "+y": np.array([0.0, 1.0, 0.0]),
    "-y": np.array([0.0, -1.0, 0.0]),
    "+z": np.array([0.0, 0.0, 1.0]),
    "-z": np.array([0.0, 0.0, -1.0]),
}


def load_config(path: str | Path) -> RuntimeConfig:
    with Path(path).open("r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)

    camera_to_base = np.array(raw["camera_to_base"], dtype=float)
    if camera_to_base.shape != (4, 4):
        raise ValueError("camera_to_base 必须是 4x4 矩阵")

    axis = raw.get("backward_axis_in_base", "-x")
    if axis not in _AXIS_MAP:
        raise ValueError(f"未知偏移轴: {axis}")

    return RuntimeConfig(
        camera_to_base=camera_to_base,
        backward_offset_m=float(raw.get("backward_offset_m", 0.15)),
        backward_axis_in_base=axis,
        loop_hz=int(raw.get("loop_hz", 30)),
        ur3_ip=str(raw.get("ur3_ip", "192.168.1.10")),
        rtde_frequency=int(raw.get("rtde_frequency", 125)),
        smoothing_alpha=float(raw.get("smoothing_alpha", 0.25)),
    )


def get_backward_unit_vector(axis: Axis) -> np.ndarray:
    return _AXIS_MAP[axis].copy()
