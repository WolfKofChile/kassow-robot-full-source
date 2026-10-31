# Phase 1 v5 test checklist

1. Set Teach Pendant Master Speed low (5–10%) and clear the cell.
2. Confirm GUI shows `Joint feedback: KORD direct • LIVE`.
3. APP ENABLE.
4. Capture all four poses A, A', B, B'.
5. Ensure A' is directly above A, and B' directly above B, with approximately the same tool orientation.
6. Test MoveJoint to A' and B' separately at low speed. Observe the entire robot/gripper/product envelope; MoveJoint is not collision-planned.
7. Test local A' <-> A and B' <-> B geometry before full cycle.
8. Start Phase 1 and verify states appear in order:
   - STEP_1_MOVEJOINT_A_PRIME
   - STEP_2_PICK_LINEAR
   - STEP_3_MOVEJOINT_B_PRIME
   - STEP_4_PLACE_LINEAR
   - STEP_5_HOME
   - DONE
9. Verify J1..J7 and 3D model update continuously during MoveJoint segments.
10. If a MoveLinear step stops progressing for 30 s, the no-progress watchdog moves the process to ERROR.
