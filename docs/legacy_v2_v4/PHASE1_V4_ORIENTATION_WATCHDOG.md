# Phase 1 v4 change summary

- Horizontal A_SAFE -> B_SAFE uses `a_rot` for both endpoints.
- Added same-XYZ orientation-only target above B: `b_safe_a/a_rot -> b_safe_b/b_rot`.
- B_SAFE -> B' descent starts only after the B orientation target is physically confirmed.
- `_execute_linear_target()` now checks both XYZ and wrapped RPY error.
- Added 30-second **no-progress** watchdog for Phase-1 Cartesian moves.
- HOME remains `[-6, -14, 4, 108, 0, 77, -1.5]` degrees.
