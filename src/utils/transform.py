from __future__ import annotations

import numpy as np


def transform_point(T: np.ndarray, point_xyz: np.ndarray) -> np.ndarray:
    """使用4x4齐次矩阵变换3D点。"""
    p = np.ones(4, dtype=float)
    p[:3] = point_xyz
    out = T @ p
    return out[:3]


def ema_filter(prev: np.ndarray | None, cur: np.ndarray, alpha: float) -> np.ndarray:
    if prev is None:
        return cur
    return alpha * cur + (1.0 - alpha) * prev
