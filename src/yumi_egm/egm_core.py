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
import time
import numpy as np
from typing import Tuple, List, Optional
from pathlib import Path
import pinocchio as pin
from scipy.spatial.transform import Rotation as R
from . import egm_pb2

BUFFER_SIZE = 2**16


class RobustIKSolver:
    """
    Singularity-avoiding IK solver for ABB YuMi using Pinocchio.

    Implements nullspace projection to keep joints away from singular configurations,
    specifically avoiding theta_2 = 0 and theta_6 = 0 (wrist and elbow singularities).

    Singularity classification is based on:
        Milad Asgari, Ilian A. Bonev, Clément Gosselin,
        "Singularities of ABB's YuMi 7-DOF robot arm",
        Mechanism and Machine Theory, Volume 205, 2025, 105884, ISSN 0094-114X,
        https://doi.org/10.1016/j.mechmachtheory.2024.105884

    Args:
        urdf_path: Path to YuMi URDF file
        arm: 'left' or 'right' arm
        th2_min_abs_deg: Minimum absolute angle for joint 2 (degrees)
        th6_min_abs_deg: Minimum absolute angle for joint 6 (degrees)
        w_sing: Weight for singularity avoidance vs pose tracking (0-1)
        damp: Damped least squares damping factor
        max_iters: Maximum IK iterations
        tol: Convergence tolerance (m for position, rad for orientation)

    Note:
        Joint numbering follows ABB's convention: 1, 2, 7, 3, 4, 5, 6 (physical order)
    """

    def __init__(
        self,
        urdf_path: str,
        arm: str = 'right',
        th2_min_abs_deg: float = 15.0,
        th6_min_abs_deg: float = 15.0,
        w_sing: float = 0.05,
        damp: float = 1e-2,
        max_iters: int = 150,
        tol: float = 5e-4
    ):

        self.arm = arm.lower()
        if self.arm not in ['left', 'right']:
            raise ValueError("arm must be 'left' or 'right'")

        # Load model
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()

        # IK parameters
        self.th2_min_abs = np.deg2rad(th2_min_abs_deg)
        self.th6_min_abs = np.deg2rad(th6_min_abs_deg)
        self.w_sing = w_sing
        self.damp = damp
        self.max_iters = max_iters
        self.tol = tol

        # Find TCP frame and critical joints
        arm_suffix = '_l' if self.arm == 'left' else '_r'
        self._find_frame_and_joints(arm_suffix)

        print(f"[RobustIK] Initialized for {arm} arm")
        print(f"  Model has {self.model.nq} configuration DOFs")
        print(f"  TCP frame: {self.tcp_name}")
        print(f"  Arm joint indices: {self.arm_joint_indices}")
        print(f"  Joint 2 (theta2): {self.th2_name} (idx {self.idx_th2})")
        print(f"  Joint 6 (theta6, paper's θ₆): {self.th6_name} (idx {self.idx_th6})")

    def _find_frame_and_joints(self, arm_suffix: str):
        """
        Resolve TCP frame and joint config indices directly from known URDF names.

        Joint order follows ABB convention: 1, 2, 7, 3, 4, 5, 6
        TCP frame is yumi_link_7_r / yumi_link_7_l
        """
        # TCP frame — fixed name in the URDF
        self.tcp_name = f"yumi_link_7{arm_suffix}"
        self.frame_id = self.model.getFrameId(self.tcp_name)

        # All 7 arm joints in ABB physical order: 1, 2, 7, 3, 4, 5, 6
        arm_joint_names = [
            f"yumi_joint_1{arm_suffix}",
            f"yumi_joint_2{arm_suffix}",
            f"yumi_joint_7{arm_suffix}",
            f"yumi_joint_3{arm_suffix}",
            f"yumi_joint_4{arm_suffix}",
            f"yumi_joint_5{arm_suffix}",
            f"yumi_joint_6{arm_suffix}",
        ]
        self.arm_joint_indices = [self._joint_idx(n) for n in arm_joint_names]

        # Singularity joints (paper uses consecutive 1-7 numbering, not ABB RAPID numbering):
        #   theta_2 = 0 → Category A: L1≡L3 (shoulder singularity) → arm_joint_names[1] = yumi_joint_2
        #   theta_6 = 0 → Category B: L5≡L7 (wrist singularity)    → arm_joint_names[5] = yumi_joint_5
        # Kinematic order: yumi_joint_1,2,7,3,4,5,6 → paper joints 1,2,3,4,5,6,7
        self.th2_name = arm_joint_names[1]   # yumi_joint_2 = paper's θ₂
        self.idx_th2 = self.arm_joint_indices[1]
        self.th6_name = arm_joint_names[5]   # yumi_joint_5 = paper's θ₆ (NOT yumi_joint_6 = θ₇)
        self.idx_th6 = self.arm_joint_indices[5]

    def _joint_idx(self, joint_name: str) -> int:
        """Get configuration vector index for a joint."""
        jid = self.model.getJointId(joint_name)
        if jid == 0:
            raise ValueError(f"Joint '{joint_name}' not found")
        return self.model.joints[jid].idx_q

    def _arm_to_full_config(self, q_arm: np.ndarray) -> np.ndarray:
        """
        Convert 7-joint arm configuration to full model configuration.

        Args:
            q_arm: 7-element array with arm joint angles

        Returns:
            Full configuration vector for the model (size model.nq)
        """
        q_full = np.zeros(self.model.nq)
        for i, idx in enumerate(self.arm_joint_indices):
            q_full[idx] = q_arm[i]
        return q_full

    def _full_to_arm_config(self, q_full: np.ndarray) -> np.ndarray:
        """
        Extract 7-joint arm configuration from full model configuration.

        Args:
            q_full: Full configuration vector (size model.nq)

        Returns:
            7-element array with arm joint angles
        """
        q_arm = np.zeros(7)
        for i, idx in enumerate(self.arm_joint_indices):
            q_arm[i] = q_full[idx]
        return q_arm

    def _damped_pinv(self, J: np.ndarray) -> np.ndarray:
        """Damped pseudo-inverse: J^T (J J^T + λ^2 I)^-1."""
        JJt = J @ J.T
        return J.T @ np.linalg.solve(JJt + (self.damp ** 2) * np.eye(6), np.eye(6))

    def _keepout_gradient(self, theta: float, theta_min_abs: float) -> float:
        """
        Gradient of keep-out penalty for singular configurations.

        Penalty = 0 if |theta| >= theta_min_abs
                  (theta_min_abs - |theta|)^2 if inside band
        """
        a = abs(theta)
        if a >= theta_min_abs:
            return 0.0
        s = np.sign(theta) if a > 1e-9 else 1.0
        return 2.0 * (theta_min_abs - a) * (-s)

    def solve_ik(
        self,
        q0: np.ndarray,
        target_pos_m: np.ndarray,
        target_quat_wxyz: np.ndarray,
        timing: bool = False
    ) -> Tuple[np.ndarray, bool]:
        """
        Solve IK with singularity avoidance.

        Args:
            q0: Initial joint configuration (radians, 7 joints for the arm)
            target_pos_m: Target position [x, y, z] in meters
            target_quat_wxyz: Target orientation quaternion [w, x, y, z]
            timing: Print IK solve time and iteration count if True

        Returns:
            (q_solution, converged): Solution joint angles (7 joints) and convergence flag
        """
        t0 = time.perf_counter()

        # Convert 7-joint arm config to full model config
        q = self._arm_to_full_config(q0)

        # Convert quaternion to rotation matrix for Pinocchio SE3
        quat_xyzw = np.array([
            target_quat_wxyz[1],
            target_quat_wxyz[2],
            target_quat_wxyz[3],
            target_quat_wxyz[0]
        ])
        M_des = pin.SE3(R.from_quat(quat_xyzw).as_matrix(), target_pos_m)

        converged = False
        for i in range(self.max_iters):
            # Forward kinematics
            pin.forwardKinematics(self.model, self.data, q)
            pin.updateFramePlacements(self.model, self.data)

            # Compute error
            M_cur = self.data.oMf[self.frame_id]
            M_err = M_cur.actInv(M_des)  # current^-1 * desired
            err6 = pin.log6(M_err).vector  # 6D error in local frame

            if np.linalg.norm(err6) < self.tol:
                converged = True
                break

            # Jacobian in local frame
            J = pin.computeFrameJacobian(
                self.model, self.data, q, self.frame_id, pin.ReferenceFrame.LOCAL
            )
            Jp = self._damped_pinv(J)

            # Task space correction
            # M_err = M_cur^-1 * M_des, so err6 already points towards target
            dq_task = Jp @ err6

            # Nullspace singularity avoidance
            N = np.eye(self.model.nv) - Jp @ J
            grad = np.zeros(self.model.nv)
            grad[self.idx_th2] += self._keepout_gradient(q[self.idx_th2], self.th2_min_abs)
            grad[self.idx_th6] += self._keepout_gradient(q[self.idx_th6], self.th6_min_abs)

            # Combined velocity
            dq = dq_task - self.w_sing * (N @ grad)

            # Integrate (handles quaternion joints correctly)
            q = pin.integrate(self.model, q, 0.6 * dq)

            # Clamp arm joints to model limits to prevent unbounded growth
            for idx in self.arm_joint_indices:
                q[idx] = np.clip(
                    q[idx],
                    self.model.lowerPositionLimit[idx],
                    self.model.upperPositionLimit[idx]
                )

        # Extract and return 7-joint arm configuration
        q_arm_solution = self._full_to_arm_config(q)

        if timing:
            elapsed_ms = (time.perf_counter() - t0) * 1000
            status = "converged" if converged else "did not converge"
            print(f"[IK] {status} in {i + 1} iters, {elapsed_ms:.2f} ms")

        return q_arm_solution, converged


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

    def __init__(
        self,
        pc_ip: str = '127.0.0.1',
        port: int = 6511,
        arm: Optional[str] = None,
        urdf_path: Optional[str] = None,
    ):
        """
        Initialize EGM controller with network configuration.

        Args:
            pc_ip: IP address of this PC. '192.168.125.2' for real robot, '127.0.0.1' for sim.
            port: UDP port number (6511 = left, 6512 = right for YuMi).
            arm: 'left' or 'right'. If provided, the singularity-avoiding IK solver is
                 pre-initialized so set_cartesian_pose_robust() needs no arm argument.
            urdf_path: Path to yumi.urdf. Auto-detected from src/ if None.
        """
        self.pc_ip = pc_ip
        self.port = port
        self._arm: Optional[str] = arm.lower() if arm else None

        # Create and bind UDP socket
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind((pc_ip, port))

        # Robot state
        self._joint_positions = np.array([])
        self._cartesian_position = np.array([0.0, 0.0, 0.0])
        self._cartesian_orientation = np.array([1.0, 0.0, 0.0, 0.0])  # quaternion
        self._timestamp = 0

        # Robust IK solver — pre-initialize if arm is known, else lazy on first call
        self._ik_solver: Optional[RobustIKSolver] = None
        self._last_ik_q_urdf: Optional[np.ndarray] = None  # last IK solution (URDF order, radians)
        if self._arm is not None:
            resolved_urdf = self._resolve_urdf(urdf_path)
            self._ik_solver = RobustIKSolver(str(resolved_urdf), arm=self._arm)

        print(f"[EGM] Controller initialized - Listening on {pc_ip}:{port}"
              + (f" ({self._arm} arm)" if self._arm else ""))

    def _resolve_urdf(self, urdf_path: Optional[str] = None) -> Path:
        """Resolve URDF path, auto-detecting from src/ if not provided."""
        if urdf_path is not None:
            return Path(urdf_path)
        candidate = Path(__file__).parent.parent / "yumi.urdf"
        if not candidate.exists():
            raise FileNotFoundError(
                f"URDF not found at {candidate}. Pass urdf_path= explicitly."
            )
        return candidate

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
    
    def recv_feedback(self):
        """Receive one packet from the robot to populate feedback state (no command sent)."""
        data, _ = self._socket.recvfrom(BUFFER_SIZE)
        robot_msg = egm_pb2.EgmRobot()
        robot_msg.ParseFromString(data)
        self._timestamp = robot_msg.header.tm
        joints = list(robot_msg.feedBack.joints.joints)
        external = list(robot_msg.feedBack.externalJoints.joints)
        self._joint_positions = np.array(joints + external) if external else np.array(joints)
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
            # Reset IK warm-start so next set_cartesian_pose_robust re-seeds from feedback
            # (only relevant when user explicitly switches back from joint to robust mode)
            self._last_ik_q_urdf = None
            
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

    def set_cartesian_pose_robust(
        self,
        position_mm: np.ndarray,
        quaternion_wxyz: np.ndarray,
        urdf_path: Optional[str] = None,
        **ik_kwargs
    ):
        """
        Send desired Cartesian pose using singularity-avoiding IK.

        The arm side is determined by the ``arm`` argument passed to
        ``EGMController.__init__``.  The IK solver is pre-initialized there, so
        this call has no per-call overhead beyond one IK solve (~1 ms).

        Args:
            position_mm: Target position [x, y, z] in mm
            quaternion_wxyz: Target orientation [w, x, y, z]
            urdf_path: Path to URDF. Only needed if arm was NOT given at init.
            **ik_kwargs: Passed to RobustIKSolver if solver is not yet initialized:
                - th2_min_abs_deg: Min |theta2| in degrees (default: 15)
                - th6_min_abs_deg: Min |theta6| in degrees (default: 15)
                - w_sing: Singularity avoidance weight (default: 0.10)
                - damp: Damping factor (default: 1e-2)
                - max_iters: Max IK iterations (default: 80)
                - tol: Convergence tolerance (default: 1e-4)

        Returns:
            converged: True if IK converged successfully

        Example:
            >>> right = EGMController('192.168.125.2', 6512, arm='right')
            >>> right.set_cartesian_pose_robust([300, -200, 400], [1, 0, 0, 0])
        """
        # Lazy init fallback if arm was not given at construction
        if self._ik_solver is None:
            if self._arm is None:
                raise ValueError(
                    "arm side is unknown. Pass arm='left'/'right' to "
                    "EGMController.__init__() or call "
                    "set_cartesian_pose_robust(..., arm='right') once."
                )
            self._ik_solver = RobustIKSolver(
                str(self._resolve_urdf(urdf_path)), arm=self._arm, **ik_kwargs
            )

        # EGM feedback joint order (RAPID): [j1, j2, j3, j4, j5, j6, j7_ext]
        # URDF kinematic order (solver):     [j1, j2, j7_ext, j3, j4, j5, j6]
        _RAPID_TO_URDF = [0, 1, 6, 2, 3, 4, 5]
        _URDF_TO_RAPID = [0, 1, 3, 4, 5, 6, 2]

        # Warm-start IK from the previous IK solution (URDF order).
        # On the first call, seed from joint feedback already in state — populated
        # by set_joint_positions in the home bootstrap. Do NOT do a separate recv
        # here; set_joint_positions below handles that. One recv per call only.
        if self._last_ik_q_urdf is None:
            self._last_ik_q_urdf = np.deg2rad(self._joint_positions[_RAPID_TO_URDF])

        # Convert target pose: mm to m
        target_pos_m = np.array(position_mm, dtype=np.float64) / 1000.0
        target_quat = np.array(quaternion_wxyz, dtype=np.float64)

        # Solve IK warm-started from last solution (URDF order)
        q_solution_rad, converged = self._ik_solver.solve_ik(
            self._last_ik_q_urdf.copy(), target_pos_m, target_quat
        )

        if not converged:
            print(
                "[EGM WARNING] Robust IK did not converge. "
                "Holding last good position."
            )
            # Don't update warm-start — keep last good solution
            q_send_rad = self._last_ik_q_urdf
        else:
            # Clamp per-step delta to 10°
            max_step_rad = np.deg2rad(10.0)
            delta = q_solution_rad - self._last_ik_q_urdf
            q_solution_rad = self._last_ik_q_urdf + np.clip(delta, -max_step_rad, max_step_rad)
            self._last_ik_q_urdf = q_solution_rad.copy()
            q_send_rad = q_solution_rad

        # Recv one packet (updates state), then send the IK solution.
        # Do this inline rather than via set_joint_positions() so we don't
        # accidentally reset _last_ik_q_urdf (which set_joint_positions does).
        cmd = np.array(np.rad2deg(q_send_rad[_URDF_TO_RAPID]), dtype=np.float64)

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

        self._send_joint_command(cmd, has_external_joint=True, address=addr)

        return converged

    def fk_tcp(self):
        """
        Compute the TCP pose in Pinocchio's URDF world frame from current joint feedback.

        This is the correct source of base_pos/base_quat for IK targets.
        Using EGM's cartesian_position directly is wrong because ABB's base frame
        and the URDF world frame are not the same.

        Returns:
            pos_mm:    np.ndarray [x, y, z] in mm (Pinocchio frame)
            quat_wxyz: np.ndarray [w, x, y, z]

        Raises:
            RuntimeError: if arm was not specified at construction (no IK solver)
        """
        if self._ik_solver is None:
            raise RuntimeError("fk_tcp() requires arm= to be set at EGMController construction.")
        if len(self._joint_positions) == 0:
            raise RuntimeError("fk_tcp() called before any joint feedback was received.")

        _RAPID_TO_URDF = [0, 1, 6, 2, 3, 4, 5]
        q_urdf_rad = np.deg2rad(self._joint_positions[_RAPID_TO_URDF])
        q_full = self._ik_solver._arm_to_full_config(q_urdf_rad)

        pin.forwardKinematics(self._ik_solver.model, self._ik_solver.data, q_full)
        pin.updateFramePlacements(self._ik_solver.model, self._ik_solver.data)
        T = self._ik_solver.data.oMf[self._ik_solver.frame_id]

        pos_mm = T.translation * 1000.0
        q_xyzw = R.from_matrix(T.rotation).as_quat()
        quat_wxyz = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])
        return pos_mm, quat_wxyz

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
