# RobotStudio RAPID Programs

This folder contains RAPID programs for ABB YuMi (IRB 14000) robot.

## Source

These programs are based on [ABB_EGM_Python](https://github.com/rparak/ABB_EGM_Python) repository by Roman Parak.

## Files

- **T_ROB_L/Module1.mod**: RAPID program for left arm (ROB_L) EGM joint control
- **T_ROB_R/Module1.mod**: RAPID program for right arm (ROB_R) EGM joint control

## Setup Instructions on physical robot

### 1. Configure UDPUC Device on Robot Controller

Before loading the RAPID program, configure the UDPUC device:

1. On FlexPendant: **Control Panel → Configuration → Communication → Transmission Protocol**
2. Add new UDPUC device:
   - **Name**: `ROB_L` (for left arm) or `ROB_R` (for right arm)
   - **Type**: UDPUC
   - **Remote Address**: `192.168.125.2` (your PC's IP)
   - **Remote Port**: `6511` for ROB_L and `6512` for ROB_R
   - **Local Port**: `0`
3. **Restart the controller** for changes to take effect

### 2. Load RAPID Program

1. Copy the appropriate Module1.mod to the robot controller
2. Set robot to AUTO mode
3. Set program pointer to main

### 3. Run

1. Press **Play** on FlexPendant
2. Robot will move to home position and wait in EGMRunJoint
3. Run your Python script

## Program Behavior

The RAPID program:
1. Moves robot to home position: `[0, -130, 30, 0, 40, 0]` with external axis `[135]`
2. Initializes EGM communication
3. Enters continuous loop waiting for joint commands from Python
4. On communication timeout, displays error and retries
