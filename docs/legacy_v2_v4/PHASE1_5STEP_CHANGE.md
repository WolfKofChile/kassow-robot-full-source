# Phase 1 — 5-step vertical approach/retract sequence

Automatic cycle:

1. Move to A' = A.X/Y with Z raised by configurable clearance.
2. Descend A' -> A, close gripper, retract A -> A'.
3. Lift to shared SAFE_Z, transfer A_SAFE -> B_SAFE horizontally at constant Z, then lower to B'.
4. Descend B' -> B, open gripper, retract B -> B'.
5. MoveJoint from B' to HOME.

HOME joint configuration:

`[-6.0, -14.0, 4.0, 108.0, 0.0, 77.0, -1.5] deg`

A/B capture now stores both the 7-joint configuration and the current TCP BASE pose (XYZ + RPY). Existing A/B data from older builds must be re-captured once so A' and B' can be generated safely.

A'/B' clearance and Cartesian speed are adjustable in the Phase 1 dialog. Default clearance is +80 mm and default Cartesian speed is 20 mm/s.
