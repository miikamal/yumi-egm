#!/usr/bin/env python3
"""
YuMi EGM pose control example - both arms

- No interpolation

Requirements:
- RAPID in POSE mode for BOTH arms:
    VAR num egm_mode := 2;
  then restart RAPID program.
"""

import sys
import time
import argparse
import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, "../src")
from yumi_egm import EGMController


# ABB EGM uses wxyz; SciPy uses xyzw
def wxyz_to_xyzw(q):
    return np.array([q[1], q[2], q[3], q[0]], dtype=float)


def xyzw_to_wxyz(q):
    return np.array([q[3], q[0], q[1], q[2]], dtype=float)


def hold_pose_both(left, right, pos_L, q_L, pos_R, q_R, hold_seconds):
    left.set_cartesian_pose(pos_L, q_L)
    right.set_cartesian_pose(pos_R, q_R)
    time.sleep(hold_seconds)


def main():
    parser = argparse.ArgumentParser(description="YuMi EGM pose control example - both arms")
    parser.add_argument("--sim", action="store_true",
                        help="Use simulation (127.0.0.1) instead of real robot (192.168.125.2)")
    args = parser.parse_args()

    PC_IP = "127.0.0.1" if args.sim else "192.168.125.2"
    PORT_LEFT = 6511
    PORT_RIGHT = 6512

    # ---------------- Easy knobs ----------------
    step_mm = 50.0          # 5 cm
    step_deg = 10.0          # 10 degrees
    hold_seconds = 3       # hold each target this long
    # -------------------------------------------

    print("=" * 60)
    print("YuMi EGM POSE BIG STEP TEST - Both Arms")
    print(f"Mode: {'SIMULATION' if args.sim else 'REAL ROBOT'}")
    print("=" * 60)

    print("\nMake sure:")
    print("  1. RAPID programs are running for BOTH arms")
    print("  2. egm_mode is POSE (VAR num egm_mode := 2) for BOTH arms")
    print("  3. You restarted RAPID after changing egm_mode")
    if not args.sim:
        print("  4. Robot is in AUTO mode and motors are ON")

    print("\nStarting in 2 seconds...")
    time.sleep(2)

    with EGMController(PC_IP, PORT_LEFT) as left, \
         EGMController(PC_IP, PORT_RIGHT) as right:

        print("\n[EGM] Connected. Reading base poses...")

        # One cycle to populate feedback
        left.set_cartesian_pose(left.cartesian_position, left.cartesian_orientation)
        right.set_cartesian_pose(right.cartesian_position, right.cartesian_orientation)

        base_pos_L = left.cartesian_position.copy()
        base_q_L = left.cartesian_orientation.copy()

        base_pos_R = right.cartesian_position.copy()
        base_q_R = right.cartesian_orientation.copy()

        base_rot_L = R.from_quat(wxyz_to_xyzw(base_q_L))
        base_rot_R = R.from_quat(wxyz_to_xyzw(base_q_R))

        # ---------------- Position steps ----------------
        print(f"\nX +{step_mm}mm (step) -> back")
        hold_pose_both(left, right,
                       base_pos_L + np.array([step_mm, 0, 0]), base_q_L,
                       base_pos_R + np.array([step_mm, 0, 0]), base_q_R,
                       hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        print(f"Y +{step_mm}mm (step) -> back")
        hold_pose_both(left, right,
                       base_pos_L + np.array([0, step_mm, 0]), base_q_L,
                       base_pos_R + np.array([0, step_mm, 0]), base_q_R,
                       hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        print(f"Z +{step_mm}mm (step) -> back")
        hold_pose_both(left, right,
                       base_pos_L + np.array([0, 0, step_mm]), base_q_L,
                       base_pos_R + np.array([0, 0, step_mm]), base_q_R,
                       hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        # ---------------- Rotation steps ----------------
        print(f"\nRx +{step_deg}deg (step) -> back")
        tgt_q_L = xyzw_to_wxyz((R.from_euler('x', step_deg, degrees=True) * base_rot_L).as_quat())
        tgt_q_R = xyzw_to_wxyz((R.from_euler('x', step_deg, degrees=True) * base_rot_R).as_quat())
        hold_pose_both(left, right, base_pos_L, tgt_q_L, base_pos_R, tgt_q_R, hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        print(f"Ry +{step_deg}deg (step) -> back")
        tgt_q_L = xyzw_to_wxyz((R.from_euler('y', step_deg, degrees=True) * base_rot_L).as_quat())
        tgt_q_R = xyzw_to_wxyz((R.from_euler('y', step_deg, degrees=True) * base_rot_R).as_quat())
        hold_pose_both(left, right, base_pos_L, tgt_q_L, base_pos_R, tgt_q_R, hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        print(f"Rz +{step_deg}deg (step) -> back")
        tgt_q_L = xyzw_to_wxyz((R.from_euler('z', step_deg, degrees=True) * base_rot_L).as_quat())
        tgt_q_R = xyzw_to_wxyz((R.from_euler('z', step_deg, degrees=True) * base_rot_R).as_quat())
        hold_pose_both(left, right, base_pos_L, tgt_q_L, base_pos_R, tgt_q_R, hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        print("\n[EGM] BIG step test complete.")

        print("\nLeft final TCP (mm): ", left.cartesian_position)
        print("Right final TCP (mm):", right.cartesian_position)


if __name__ == "__main__":
    main()