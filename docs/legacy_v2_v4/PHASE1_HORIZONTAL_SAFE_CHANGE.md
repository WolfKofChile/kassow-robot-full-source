# Phase 1 V3 - Constant-Z safe transfer

The loaded-product transfer no longer goes directly from A' to B'.

Definitions:
- A' = (A.x, A.y, A.z + approach_height)
- B' = (B.x, B.y, B.z + approach_height)
- SAFE_Z = max(A'.z, B'.z) + safe_transit_margin
- A_SAFE = (A.x, A.y, SAFE_Z)
- B_SAFE = (B.x, B.y, SAFE_Z)

Five high-level steps:
1. Current -> A'
2. A' -> A -> GRIP -> A' -> A_SAFE
3. A_SAFE -> B_SAFE at constant SAFE_Z, then B_SAFE -> B'
4. B' -> B -> RELEASE -> B' -> B_SAFE
5. B_SAFE -> HOME

Default safe transit margin is 50 mm and can be changed in the Phase 1 dialog.
The horizontal carrying move therefore stays at one fixed Z even when taught B is much lower than A.
