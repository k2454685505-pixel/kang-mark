from __future__ import annotations

import argparse
import time

import numpy as np

from config import get_backward_unit_vector, load_config
from planner import compute_tracking_goal
from robot.ur3_mit_controller import MitCommand, UR3MITController
from utils.keyboard_control import KeyboardGate
from utils.transform import ema_filter, transform_point
from vision.orbbec_tracker import OrbbecCenterObjectTracker


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="视觉中心目标跟随 UR3")
    parser.add_argument("--config", default="config/handeye_calibration.yaml", help="配置文件路径")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    cfg = load_config(args.config)

    tracker = OrbbecCenterObjectTracker()
    robot = UR3MITController(ip=cfg.ur3_ip, frequency=cfg.rtde_frequency)
    keys = KeyboardGate()
    keys.start()

    print("系统启动：按住 g 跟随，松开 g 停止，按 q 退出")

    filtered_obj_base = None
    backward_axis = get_backward_unit_vector(cfg.backward_axis_in_base)
    period = 1.0 / cfg.loop_hz

    try:
        while not keys.state.should_quit:
            t0 = time.time()
            det = tracker.detect_center_object_3d()
            if det is None:
                time.sleep(period)
                continue

            obj_base = transform_point(cfg.camera_to_base, det.xyz_camera)
            filtered_obj_base = ema_filter(filtered_obj_base, obj_base, cfg.smoothing_alpha)
            goal_xyz = compute_tracking_goal(filtered_obj_base, backward_axis, cfg.backward_offset_m)

            if keys.state.follow_active:
                q_target = robot.solve_ik_for_target_xyz(goal_xyz)
                q_actual = robot.get_actual_q()
                qd_des = (q_target - q_actual) / max(period, 1e-3)
                tau_ff = np.zeros(6, dtype=float)
                cmd = MitCommand(q=q_target, qd=qd_des, tau_ff=tau_ff)
                robot.send_mit_command(cmd)
                print(f"[FOLLOW] obj={filtered_obj_base.round(4)} goal={goal_xyz.round(4)}")
            else:
                robot.hold_position()

            dt = time.time() - t0
            if dt < period:
                time.sleep(period - dt)
    finally:
        keys.stop()
        tracker.close()
        robot.hold_position()
        robot.disconnect()
        print("程序已退出")


if __name__ == "__main__":
    main()
