MODULE Module1
    ! ## =========================================================================== ##
    ! MIT License
    ! Copyright (c) 2023 Roman Parak, 2025-2026 Miika Malin
    ! ## =========================================================================== ##

    ! Identifier for the EGM correction
    LOCAL VAR egmident egm_id;

    ! Base frame / work object for EGM
    LOCAL PERS wobjdata egm_wobj := [FALSE, TRUE, "", [[0.0, 0.0, 0.0],[1.0, 0.0, 0.0, 0.0]], [[0.0, 0.0, 0.0],[1.0, 0.0, 0.0, 0.0]]];

    ! ----------------------------
    ! Manual mode selection
    ! 1 = Joint control
    ! 2 = EEF Pose control
    !
    ! Change this value manually and RESTART the RAPID program.
    ! ----------------------------
    VAR num egm_mode := 2;

    ! Joint convergence window (deg)
    LOCAL CONST egm_minmax egm_condition_orient := [-0.1, 0.1];

    ! Pose convergence windows
    ! Linear (mm)
    LOCAL CONST egm_minmax egm_condition_lin := [-1.0, 1.0];
    ! Rotation (deg)
    LOCAL CONST egm_minmax egm_condition_rot := [-0.5, 0.5];

    ! Pose frames (identity)
    LOCAL CONST pose egm_posecor  := [[0,0,0],[1,0,0,0]];
    LOCAL CONST pose egm_posesens := [[0,0,0],[1,0,0,0]];


    ! ------------------------------------------------------------------
    ! Helper: initialize one EGM session (reset + get id + setup UC)
    ! ------------------------------------------------------------------
    PROC EGM_INIT()
        EGMReset egm_id;
        EGMGetId egm_id;

        IF egm_mode = 1 THEN
            TPWrite "EGM INIT: JOINT mode";
            EGMSetupUC ROB_L, egm_id, "default", "ROB_L",
                       \Joint,
                       \CommTimeout:=2.0;
        ELSE
            TPWrite "EGM INIT: POSE mode";
            EGMSetupUC ROB_L, egm_id, "default", "ROB_L",
                       \Pose,
                       \CommTimeout:=10.0;
        ENDIF
    ENDPROC


    ! ------------------------------------------------------------------
    ! Main entry
    ! ------------------------------------------------------------------
    PROC Main()
        ! Move to the starting position before enabling EGM
        MoveAbsJ [[0,-130,30,0,40,0],
                  [135,9E9,9E9,9E9,9E9,9E9]],
                 v100, fine, tool0 \WObj:=wobj0;

        ! Start EGM server loop
        EGM_SERVER;
    ENDPROC


    ! ------------------------------------------------------------------
    ! EGM server: one RAPID run, many Python connections
    ! Mode is chosen at program start via egm_mode.
    ! ------------------------------------------------------------------
    PROC EGM_SERVER()

        EGM_INIT;

        WHILE TRUE DO

            IF egm_mode = 1 THEN
                ! ---------------- JOINT MODE ----------------

                EGMActJoint egm_id,
                            \WObj:=egm_wobj,
                            \J1:=egm_condition_orient
                            \J2:=egm_condition_orient
                            \J3:=egm_condition_orient
                            \J4:=egm_condition_orient
                            \J5:=egm_condition_orient
                            \J6:=egm_condition_orient
                            \J7:=egm_condition_orient
                            \LpFilter:=100
                            \SampleRate:=4
                            \MaxPosDeviation:=1000
                            \MaxSpeedDeviation:=1000;

                TPWrite "EGM (JOINT): waiting for Python client...";

                EGMRunJoint egm_id, EGM_STOP_HOLD,
                            \J1 \J2 \J3 \J4 \J5 \J6 \J7
                            \CondTime:=0.0
                            \RampInTime:=0.1
                            \RampOutTime:=0.1
                            \PosCorrGain:=1.0;

            ELSE
                ! ---------------- POSE MODE ----------------
                ! NOTE: This expects your Python to send planned.cartesian
                ! (pos + quaternion) corrections.

                EGMActPose egm_id \Tool:=tool0 \WObj:=egm_wobj,
                           egm_posecor, EGM_FRAME_WOBJ,
                           egm_posesens, EGM_FRAME_WOBJ
                           \x:=egm_condition_lin
                           \y:=egm_condition_lin
                           \z:=egm_condition_lin
                           \rx:=egm_condition_rot
                           \ry:=egm_condition_rot
                           \rz:=egm_condition_rot
                           \LpFilter:=100
                           \SampleRate:=4
                           \MaxPosDeviation:=1000
                           \MaxSpeedDeviation:=10;

                TPWrite "EGM (POSE): waiting for Python client...";

                EGMRunPose egm_id, EGM_STOP_HOLD
                           \x \y \z \rx \ry \rz
                           \CondTime:=5.0
                           \RampInTime:=0.1
                           \RampOutTime:=0.1
                           \PosCorrGain:=1.0;
            ENDIF

            EGM_INIT;

        ENDWHILE

        ERROR
            IF ERRNO = ERR_UDPUC_COMM THEN
                TPWrite "EGM: communication timeout -> waiting for next Python run.";
                EGM_INIT;
                TRYNEXT;
            ELSE
                TPWrite "EGM: unexpected error: " \Num:=ERRNO;
                STOP;
            ENDIF
    ENDPROC

ENDMODULE