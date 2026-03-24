from __future__ import annotations

from dataclasses import dataclass

import numpy as np

try:
    import rtde_control  # type: ignore
    import rtde_receive  # type: ignore
except ImportError:  # pragma: no cover
    rtde_control = None
    rtde_receive = None


@dataclass(slots=True)
class MitCommand:
    q: np.ndarray
    qd: np.ndarray
    tau_ff: np.ndarray


class UR3MITController:
    """
    UR3 控制器:
    - 提供从目标笛卡尔位姿到关节角的 IK 调用接口（通过 UR 控制器内置 getInverseKinematics）
    - 使用类似 MIT 模式的混合命令思想 (位置/速度/前馈力矩参数化)

    注: UR RTDE 主要支持位置/速度接口，真实力矩模式能力受控制器固件与安全配置限制。
    这里将 tau_ff 作为扩展字段保留，可接入外部低层驱动。
    """

    def __init__(self, ip: str, frequency: int = 125) -> None:
        self._mock_mode = rtde_control is None or rtde_receive is None
        self.frequency = frequency
        self.dt = 1.0 / frequency
        self._rtde_c = None
        self._rtde_r = None

        if not self._mock_mode:
            self._rtde_c = rtde_control.RTDEControlInterface(ip, frequency)
            self._rtde_r = rtde_receive.RTDEReceiveInterface(ip, frequency)

    def disconnect(self) -> None:
        if self._rtde_c is not None:
            self._rtde_c.stopScript()
            self._rtde_c.disconnect()
        if self._rtde_r is not None:
            self._rtde_r.disconnect()

    def get_actual_q(self) -> np.ndarray:
        if self._mock_mode:
            return np.zeros(6, dtype=float)
        return np.array(self._rtde_r.getActualQ(), dtype=float)

    def solve_ik_for_target_xyz(self, target_xyz: np.ndarray) -> np.ndarray:
        """使用UR控制器内置IK，保持工具姿态不变，仅更新位置。"""
        if self._mock_mode:
            return np.array([0.0, -1.57, 1.2, -1.2, -1.57, 0.0], dtype=float)

        tcp = self._rtde_r.getActualTCPPose()  # [x,y,z,rx,ry,rz]
        target_pose = [float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2]), tcp[3], tcp[4], tcp[5]]
        seed_q = self._rtde_r.getActualQ()
        q = self._rtde_c.getInverseKinematics(target_pose, seed_q)
        return np.array(q, dtype=float)

    def send_mit_command(self, cmd: MitCommand) -> None:
        if self._mock_mode:
            return

        # 用 servoJ 发送位置 + 速度相关参数，tau_ff 预留给可用的低层接口
        lookahead_time = 0.08
        gain = 600
        self._rtde_c.servoJ(
            cmd.q.tolist(),
            speed=1.0,
            acceleration=1.2,
            time=self.dt,
            lookahead_time=lookahead_time,
            gain=gain,
        )

    def hold_position(self) -> None:
        if self._mock_mode:
            return
        self._rtde_c.servoStop()
