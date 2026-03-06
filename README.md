# Yumi Robot Control Library

Python library for controlling ABB YuMi (IRB 14000) collaborative robot using Externally Guided Motion (EGM).

## Features

- **Joint Control**: Control robot arm using joint angles
- **EEF Control**: Control end-effector position and orientation
- **Pose Reading**: Read current joint positions and end-effector poses (more demos later)
- **Real-time Communication**: UDP-based communication with 4ms cycle time

## Hardware Requirements

- ABB YuMi (IRB 14000) robot
- Direct Ethernet connection to robot controller
- Robot controller with EGM option (689-1)

## Network Setup for physical robot

1. Connect your PC to the robot controller service port via Ethernet
2. Run the network setup script:
   ```bash
   sudo ./robot_connection.sh
   ```

This configures:
- PC IP: `192.168.125.2`
- Robot IP: `192.168.125.1`

## Installation

```bash
# Install dependencies
pip install -r requirements.txt

# Or manually:
pip install numpy scipy pin protobuf==3.20.3
```

## Usage

### Simulation vs Real Robot

The demos support both simulation (RobotStudio) and real robot hardware:

**Simulation Mode:**

- Connects to `127.0.0.1` (localhost)
- Requires ABB RobotStudio with virtual controller running
- Open `robotstudio/Solution_EGM_Joint_Ctrl.rspag` in RobotStudio
- Start the virtual controller and run the RAPID program

```bash
cd demos
python joint_control.py --sim
```


**Real Robot Mode:**
```bash
cd demos
python joint_control.py
```
- Connects to `192.168.125.2` (robot network)
- Requires network configuration (see Network Setup above)
- **Robot must be in AUTO mode** (use mode selector on FlexPendant)

### RAPID Program Setup

**For Simulation (RobotStudio):**
1. Open `robotstudio/Solution_EGM_Joint_Ctrl.rspag` in ABB RobotStudio
2. Start the virtual controller
3. The RAPID programs are already configured in the pack

**For Real Robot:**
1. Load the RAPID program from `robotstudio/ABB_IRB_14000/T_ROB_L/Module1.mod` to the robot controller
2. Configure UDPUC device in robot controller:
   - Name: `ROB_L`
   - Type: UDPUC
   - Remote Address: `192.168.125.2`
   - Remote Port: `6511`
   - Local Port: `0`
3. Repeat for right arm (ROB_R, 6512)
4. Set robot to AUTO mode (use mode selector key on FlexPendant)
5. Run the RAPID program (it will wait in EGMRunJoint)
6. Run your Python script

## Project Structure

```
yumi/
├── demos/                     # Example scripts
├── src/yumi_egm/              # Core EGM library
├── robotstudio/               # RAPID programs and simulation
│   ├── Solution_EGM_Joint_Ctrl.rspag  # RobotStudio Pack & Go (simulation)
│   └── ABB_IRB_14000/         # RAPID programs for real robot
└── robot_connection.sh        # Network configuration script
```

## Attribution

This library is based on [ABB_EGM_Python](https://github.com/rparak/ABB_EGM_Python) by Roman Parak.

**Original work:**
- Author: Roman Parak
- Email: Roman.Parak@outlook.com
- License: MIT License
- Repository: https://github.com/rparak/ABB_EGM_Python

**YuMi URDF Model:**
- Source: [OrebroUniversity/yumi](https://github.com/OrebroUniversity/yumi)
- Authors: Robert Krug & Todor Stoyanov, AASS Research Center, Orebro University, Sweden
- License: BSD 2-Clause License
- File: `src/yumi.urdf`

## License

MIT License (see LICENSE file)

Original ABB_EGM_Python library © 2023 Roman Parak
Modifications © 2025-2026 Miika Malin
