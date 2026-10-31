# Phase 1 safe-transit update

The automatic pick/place route is now:

`A (PICK) -> GRIP -> HOME (SAFE TRANSIT) -> B (PLACE) -> RELEASE -> HOME -> DONE`

The same configured `HOME_JOINTS_DEG` pose is used both as the transit waypoint after pick and as the final HOME pose.

This change prevents the previous direct A -> B joint-space motion after gripping. It does not guarantee collision-free motion by itself; the configured HOME pose and the paths A -> HOME and HOME -> B must be commissioned as clear of the fixture, table, product and surrounding equipment.
