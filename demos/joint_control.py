#!/usr/bin/env python3
"""
Joint Control Demo for ABB YuMi (IRB 14000) - Both Arms

This demo shows how to control both robot arms simultaneously using joint positions.
Both arms will move through synchronized trajectories.

Requirements for real robot:
- Robot controller must have RAPID programs running for both arms (Module1.mod)
- Network must be configured (run robot_connection.sh first)
- Robot must be in AUTO mode (set via FlexPendant)

Usage:
    python joint_control.py          # Control real robot at 192.168.125.2
    python joint_control.py --sim    # Connect to simulation at 127.0.0.1
"""

import sys
import time
import argparse
import numpy as np

# Add the src directory to path
sys.path.insert(0, '../src')

from yumi_egm import EGMController


def main():
    """Main demo function."""
    
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='YuMi Joint Control Demo - Both Arms')
    parser.add_argument('--sim', action='store_true', 
                       help='Connect to simulation (127.0.0.1) instead of real robot (192.168.125.2)')
    args = parser.parse_args()
    
    # Robot connection details
    PC_IP = '127.0.0.1' if args.sim else '192.168.125.2'
    PORT_LEFT = 6511              # EGM port for left arm
    PORT_RIGHT = 6512             # EGM port for right arm
    
    print("=" * 60)
    print("YuMi Joint Control Demo - Both Arms")
    print(f"Mode: {'SIMULATION' if args.sim else 'REAL ROBOT'}")
    print("=" * 60)
    
    # Define joint positions (in degrees)
    # YuMi has 7 joints: 6 arm joints + 1 external joint
    
    # Left arm positions
    home_left = np.array([0.0, -130.0, 30.0, 0.0, 40.0, 0.0, 135.0])
    target_left = np.array([-75.0556, -142.5, 59.1416, -188.077, 103.913, -13.9756, 67.7383])
    
    # Right arm positions (mirrored movements)
    home_right = np.array([0.0, -130.0, 30.0, 0.0, 40.0, 0.0, -135.0])
    target_right = np.array([75.0556, -142.5, 59.1416, 188.077, 103.913, 13.9756, -67.7383])
    
    # Movement parameters
    duration = 5.0  # seconds
    dt = 0.004      # 4ms cycle time (250 Hz)
    
    print(f"\nConnection: PC IP {PC_IP}")
    print(f"  Left arm:  port {PORT_LEFT}")
    print(f"  Right arm: port {PORT_RIGHT}")
    print(f"Movement duration: {duration}s")
    print(f"Control frequency: {1/dt:.0f} Hz")
    print("\nMake sure:")
    print("  1. Robot RAPID programs are running for BOTH arms")
    if not args.sim:
        print("  2. robot_connection.sh has been executed")
        print("  3. Robot is in AUTO mode (use mode selector on FlexPendant)")
    print("\nStarting in 3 seconds...")
    time.sleep(3)
    
    try:
        # Initialize EGM controllers for both arms
        with EGMController(PC_IP, PORT_LEFT) as controller_left, \
             EGMController(PC_IP, PORT_RIGHT) as controller_right:
            
            print("\n[EGM] Both arms connected! Starting synchronized movement...")
            
            # Calculate number of steps
            num_steps = int(duration / dt)
            
            # Generate smooth trajectory from home to target
            print(f"\n[1/2] Moving from HOME to TARGET...")
            for i in range(num_steps):
                # Linear interpolation for both arms
                alpha = i / (num_steps - 1)
                desired_left = home_left + alpha * (target_left - home_left)
                desired_right = home_right + alpha * (target_right - home_right)
                
                # Send commands to both arms
                controller_left.set_joint_positions(desired_left, has_external_joint=True)
                controller_right.set_joint_positions(desired_right, has_external_joint=True)
                
                # Print progress
                if i % 50 == 0:
                    actual_left = controller_left.joint_positions
                    actual_right = controller_right.joint_positions
                    print(f"  Step {i}/{num_steps} - "
                          f"Left J1: {actual_left[0]:.1f}°, Right J1: {actual_right[0]:.1f}°")
            
            print("[1/2] Both arms reached target position!")
            time.sleep(0.5)
            
            # Move back from target to home
            print(f"\n[2/2] Moving back from TARGET to HOME...")
            for i in range(num_steps):
                # Linear interpolation (reversed) for both arms
                alpha = i / (num_steps - 1)
                desired_left = target_left + alpha * (home_left - target_left)
                desired_right = target_right + alpha * (home_right - target_right)
                
                # Send commands to both arms
                controller_left.set_joint_positions(desired_left, has_external_joint=True)
                controller_right.set_joint_positions(desired_right, has_external_joint=True)
                
                # Print progress
                if i % 50 == 0:
                    actual_left = controller_left.joint_positions
                    actual_right = controller_right.joint_positions
                    print(f"  Step {i}/{num_steps} - "
                          f"Left J1: {actual_left[0]:.1f}°, Right J1: {actual_right[0]:.1f}°")
            
            print("[2/2] Both arms returned to home position!")
            
            # Display final state
            print("\n" + "=" * 60)
            print("Movement Complete!")
            print("=" * 60)
            print("\nLeft Arm Final State:")
            print(f"  Joint Positions (degrees): {controller_left.joint_positions}")
            print(f"  End-Effector Position (mm): {controller_left.cartesian_position}")
            
            print("\nRight Arm Final State:")
            print(f"  Joint Positions (degrees): {controller_right.joint_positions}")
            print(f"  End-Effector Position (mm): {controller_right.cartesian_position}")
            
    except KeyboardInterrupt:
        print("\n\n[STOP] Movement interrupted by user")
    except Exception as e:
        print(f"\n\n[ERROR] {e}")
        raise
    
    print("\n[EGM] Demo finished!")


if __name__ == '__main__':
    main()
