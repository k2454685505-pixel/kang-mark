from __future__ import annotations

import numpy as np


def compute_tracking_goal(
    obj_base_xyz: np.ndarray,
    backward_axis_unit_vec: np.ndarray,
    backward_offset_m: float,
) -> np.ndarray:
    """目标 = 物体位置 + (后向单位向量 * 偏移距离)。"""
    return obj_base_xyz + backward_axis_unit_vec * backward_offset_m
