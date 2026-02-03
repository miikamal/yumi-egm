"""
## =========================================================================== ## 
MIT License

Original work Copyright (c) 2023 Roman Parak
https://github.com/rparak/ABB_EGM_Python

Modifications Copyright (c) 2025-2026 Miika Malin

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
## =========================================================================== ## 
"""

import socket
import numpy as np
from typing import Tuple, List, Optional
from . import egm_pb2

BUFFER_SIZE = 2**16


class EGMController:
    """
    Controller for ABB Robot using Externally Guided Motion (EGM).
    
    Communicates with ABB robot controller via UDP for real-time joint control.
    
    Args:
        pc_ip: IP address of this PC (bind address)
               Use '192.168.125.2' for real robot, '127.0.0.1' for simulation
        port: UDP port number, typically 6511
    
    Example:
        >>> controller = EGMController('192.168.125.2', 6511)  # Real robot
        >>> controller = EGMController('127.0.0.1', 6511)      # Simulation
        >>> controller.set_joint_positions([0, -130, 30, 0, 40, 0, 135], has_external_joint=True)
        >>> controller.close()
    """
    
    def __init__(self, pc_ip: str = '127.0.0.1', port: int = 6511):
        """Initialize EGM controller with network configuration."""
        self.pc_ip = pc_ip
        self.port = port
        
        # Create and bind UDP socket
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((pc_ip, port))
        
        # Robot state
        self._joint_positions = np.array([])
        self._cartesian_position = np.array([0.0, 0.0, 0.0])
        self._cartesian_orientation = np.array([1.0, 0.0, 0.0, 0.0])  # quaternion
        self._timestamp = 0
        
        print(f"[EGM] Controller initialized - Listening on {pc_ip}:{port}")
    
    @property
    def joint_positions(self) -> np.ndarray:
        """Get current joint positions in degrees."""
        return self._joint_positions
    
    @property
    def cartesian_position(self) -> np.ndarray:
        """Get current end-effector position [x, y, z] in mm."""
        return self._cartesian_position
    
    @property
    def cartesian_orientation(self) -> np.ndarray:
        """Get current end-effector orientation as quaternion [w, x, y, z]."""
        return self._cartesian_orientation
    
    @property
    def timestamp(self) -> float:
        """Get timestamp from last robot message in milliseconds."""
        return self._timestamp
    
    def set_joint_positions(self, positions: List[float], has_external_joint: bool = True):
        """
        Send desired joint positions to robot and receive current state.
        
        Args:
            positions: Desired joint positions in DEGREES (7 values for YuMi with external joint)
            has_external_joint: True if robot has external 7th axis (YuMi does)
        
        Note:
            This method receives robot feedback first, then sends the desired positions.
            The actual positions are stored in self.joint_positions property.
        """
        positions_array = np.array(positions, dtype=np.float64)
        
        # Receive robot feedback
        try:
            data, addr = self._socket.recvfrom(BUFFER_SIZE)
            
            # Parse robot message
            robot_msg = egm_pb2.EgmRobot()
            robot_msg.ParseFromString(data)
            
            # Update state
            self._timestamp = robot_msg.header.tm
            
            # Extract joint positions
            joints = list(robot_msg.feedBack.joints.joints)
            if has_external_joint:
                external = list(robot_msg.feedBack.externalJoints.joints)
                self._joint_positions = np.array(joints + external)
            else:
                self._joint_positions = np.array(joints)
            
            # Extract cartesian position
            self._cartesian_position = np.array([
                robot_msg.feedBack.cartesian.pos.x,
                robot_msg.feedBack.cartesian.pos.y,
                robot_msg.feedBack.cartesian.pos.z
            ])
            
            # Extract orientation (quaternion)
            self._cartesian_orientation = np.array([
                robot_msg.feedBack.cartesian.orient.u0,
                robot_msg.feedBack.cartesian.orient.u1,
                robot_msg.feedBack.cartesian.orient.u2,
                robot_msg.feedBack.cartesian.orient.u3
            ])
            
            # Send command back to the address we received from
            self._send_joint_command(positions_array, has_external_joint, addr)
            
        except socket.error as e:
            print(f"[EGM ERROR] Socket error: {e}")
            raise
    
    def _send_joint_command(self, positions: np.ndarray, has_external_joint: bool, address: Tuple[str, int]):
        """Send joint position command to robot."""
        try:
            # Create sensor message
            sensor_msg = egm_pb2.EgmSensor()
            sensor_msg.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_CORRECTION
            
            # Set desired positions
            if has_external_joint:
                sensor_msg.planned.joints.joints.extend(positions[:-1].tolist())
                sensor_msg.planned.externalJoints.joints.extend([positions[-1]])
            else:
                sensor_msg.planned.joints.joints.extend(positions.tolist())
            
            # Send to robot
            data = sensor_msg.SerializeToString()
            self._socket.sendto(data, address)
            
        except socket.error as e:
            print(f"[EGM ERROR] Failed to send command: {e}")
            raise
    
    def set_cartesian_pose(self, position_mm, quaternion_wxyz):
        """
        Send desired Cartesian pose to robot and receive current state.

        Args:
            position_mm: [x, y, z] in mm
            quaternion_wxyz: [w, x, y, z]
        """
        pos = np.array(position_mm, dtype=np.float64)
        quat = np.array(quaternion_wxyz, dtype=np.float64)

        data, addr = self._socket.recvfrom(BUFFER_SIZE)

        robot_msg = egm_pb2.EgmRobot()
        robot_msg.ParseFromString(data)

        self._timestamp = robot_msg.header.tm

        self._cartesian_position = np.array([
            robot_msg.feedBack.cartesian.pos.x,
            robot_msg.feedBack.cartesian.pos.y,
            robot_msg.feedBack.cartesian.pos.z
        ])

        self._cartesian_orientation = np.array([
            robot_msg.feedBack.cartesian.orient.u0,
            robot_msg.feedBack.cartesian.orient.u1,
            robot_msg.feedBack.cartesian.orient.u2,
            robot_msg.feedBack.cartesian.orient.u3
        ])

        joints = list(robot_msg.feedBack.joints.joints)
        external = list(robot_msg.feedBack.externalJoints.joints)
        self._joint_positions = np.array(joints + external) if external else np.array(joints)

        sensor_msg = egm_pb2.EgmSensor()
        sensor_msg.header.mtype = egm_pb2.EgmHeader.MessageType.MSGTYPE_CORRECTION

        sensor_msg.planned.cartesian.pos.x = float(pos[0])
        sensor_msg.planned.cartesian.pos.y = float(pos[1])
        sensor_msg.planned.cartesian.pos.z = float(pos[2])

        sensor_msg.planned.cartesian.orient.u0 = float(quat[0])
        sensor_msg.planned.cartesian.orient.u1 = float(quat[1])
        sensor_msg.planned.cartesian.orient.u2 = float(quat[2])
        sensor_msg.planned.cartesian.orient.u3 = float(quat[3])

        self._socket.sendto(sensor_msg.SerializeToString(), addr)

    def close(self):
        """Close the UDP connection."""
        self._socket.close()
        print("[EGM] Connection closed")
    
    def __enter__(self):
        """Context manager entry."""
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.close()


def degrees_to_radians(degrees: np.ndarray) -> np.ndarray:
    """Convert degrees to radians."""
    return np.deg2rad(degrees)


def radians_to_degrees(radians: np.ndarray) -> np.ndarray:
    """Convert radians to degrees."""
    return np.rad2deg(radians)
