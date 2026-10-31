# Phase 1 v5 change — Hybrid MoveJoint / MoveLinear

Previous v4 behavior used a generated shared SAFE-Z plane and a long Cartesian MoveLinear transfer. The observed B-side target could be collision-clear but kinematically unreachable.

v5 changes the responsibility of each motion type:

```text
LONG TRAVEL                      LOCAL PICK / PLACE
MoveJoint                        MoveLinear
current -> A'                    A' -> A
A' -> B'                         A -> A'
B' -> HOME                       B' -> B
                                 B -> B'
```

A' and B' are now taught explicitly and store both J1..J7 and TCP pose. They are no longer generated from A/B by adding Z.

No motion planner is used in this version. The operator must validate the joint-space transfer path for collision clearance.
