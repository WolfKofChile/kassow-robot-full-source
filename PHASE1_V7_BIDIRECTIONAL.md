# Phase 1 v7 — Bidirectional Hybrid Pick & Place

The same four taught poses are reused in both directions.

## A -> B
1. MoveJoint: current -> A'
2. MoveLinear: A' -> A -> GRIP -> A'
3. MoveJoint: A' -> B'
4. MoveLinear: B' -> B -> RELEASE -> B'
5. MoveJoint: B' -> HOME

## B -> A
1. MoveJoint: current -> B'
2. MoveLinear: B' -> B -> GRIP -> B'
3. MoveJoint: B' -> A'
4. MoveLinear: A' -> A -> RELEASE -> A'
5. MoveJoint: A' -> HOME

A' must remain vertically above A and B' vertically above B. Long transfer uses MoveJoint. Local approach/retract uses MoveLinear. Motion planning is intentionally deferred.

HOME remains:
`[-6.0, -14.0, 4.0, 108.0, 0.0, 77.0, -1.5]` degrees.

GUI buttons:
- `START A → B`
- `START B → A`

Optional MQTT commands are now also symmetric:
- `pick_place` = A -> B
- `pick_place_reverse` = B -> A
