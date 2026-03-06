#!/usr/bin/env python3
"""
YuMi EGM robust pose control example - both arms

Uses external Pinocchio IK to avoid singularities (theta_2=0, theta_6=0),
sending joint commands instead of Cartesian commands to bypass ABB's internal IK.

Requirements:
- RAPID in JOINT mode for BOTH arms:
    VAR num egm_mode := 1;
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
    left.set_cartesian_pose_robust(pos_L, q_L)
    right.set_cartesian_pose_robust(pos_R, q_R)
    time.sleep(hold_seconds)


def main():
    parser = argparse.ArgumentParser(description="YuMi EGM robust pose control example - both arms")
    parser.add_argument("--sim", action="store_true",
                        help="Use simulation (127.0.0.1) instead of real robot (192.168.125.2)")
    args = parser.parse_args()

    PC_IP = "127.0.0.1" if args.sim else "192.168.125.2"
    PORT_LEFT = 6511
    PORT_RIGHT = 6512

    # ---------------- Easy knobs ----------------
    step_mm = 50.0      # 5 cm
    step_deg = 10.0     # 10 degrees
    hold_seconds = 3    # hold each target this long
    # -------------------------------------------

    print("=" * 60)
    print("YuMi EGM ROBUST POSE TEST - Both Arms")
    print(f"Mode: {'SIMULATION' if args.sim else 'REAL ROBOT'}")
    print("=" * 60)

    print("\nMake sure:")
    print("  1. RAPID programs are running for BOTH arms")
    print("  2. egm_mode is JOINT (VAR num egm_mode := 1) for BOTH arms")
    print("  3. You restarted RAPID after changing egm_mode")
    if not args.sim:
        print("  4. Robot is in AUTO mode and motors are ON")

    print("\nStarting in 2 seconds...")
    time.sleep(2)

    home_L = [0.0, -130.0, 30.0, 0.0, 40.0, 0.0,  135.0]
    home_R = [0.0, -130.0, 30.0, 0.0, 40.0, 0.0, -135.0]

    with EGMController(PC_IP, PORT_LEFT,  arm='left')  as left, \
         EGMController(PC_IP, PORT_RIGHT, arm='right') as right:

        print("\n[EGM] Connected. Moving to home...")

        # Bootstrap: interpolate to home from wherever the robot actually is
        left.set_joint_positions(home_L, has_external_joint=True)
        right.set_joint_positions(home_R, has_external_joint=True)
        cur_L = left.joint_positions.copy()
        cur_R = right.joint_positions.copy()
        home_L_arr = np.array(home_L)
        home_R_arr = np.array(home_R)
        max_delta = max(np.max(np.abs(home_L_arr - cur_L[:7])),
                        np.max(np.abs(home_R_arr - cur_R[:7])))
        n = max(int(max_delta / 30.0 / 0.004), 250)  # 30 deg/s, min 1 s
        for i in range(1, n):
            a = i / (n - 1)
            left.set_joint_positions((cur_L[:7] + a * (home_L_arr - cur_L[:7])).tolist(),
                                     has_external_joint=True)
            right.set_joint_positions((cur_R[:7] + a * (home_R_arr - cur_R[:7])).tolist(),
                                      has_external_joint=True)

        # Read base poses from Pinocchio FK (correct frame for IK targets)
        base_pos_L, base_q_L = left.fk_tcp()
        base_pos_R, base_q_R = right.fk_tcp()
        base_rot_L = R.from_quat(wxyz_to_xyzw(base_q_L))
        base_rot_R = R.from_quat(wxyz_to_xyzw(base_q_R))

        print(f"\n[EGM] Base TCP R: {np.round(base_pos_R, 1)} mm")
        print(f"[EGM] Base TCP L: {np.round(base_pos_L, 1)} mm")

        # ---------------- Position steps ----------------
        print(f"\nX +{step_mm}mm (step) -> back")
        hold_pose_both(left, right,
                       base_pos_L + np.array([step_mm, 0, 0]), base_q_L,
                       base_pos_R + np.array([step_mm, 0, 0]), base_q_R, hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        print(f"Y +{step_mm}mm (step) -> back")
        hold_pose_both(left, right,
                       base_pos_L + np.array([0, step_mm, 0]), base_q_L,
                       base_pos_R + np.array([0, step_mm, 0]), base_q_R, hold_seconds)
        hold_pose_both(left, right, base_pos_L, base_q_L, base_pos_R, base_q_R, hold_seconds)

        print(f"Z +{step_mm}mm (step) -> back")
        hold_pose_both(left, right,
                       base_pos_L + np.array([0, 0, step_mm]), base_q_L,
                       base_pos_R + np.array([0, 0, step_mm]), base_q_R, hold_seconds)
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

        print("\n[EGM] Robust pose test complete.")
        print("\nLeft  final TCP (mm):", np.round(left.fk_tcp()[0], 1))
        print("Right final TCP (mm):", np.round(right.fk_tcp()[0], 1))


if __name__ == "__main__":
    main()
