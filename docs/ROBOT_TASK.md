# Bidirectional robot task contract

## Taught poses

- `A'`: approach pose above station A
- `A`: station A pose
- `B'`: approach pose above station B
- `B`: station B pose

All four supplied points must contain seven joint values plus TCP XYZ/RPY data before a task starts. No pose is invented when runtime data is incomplete.

## A to B

```text
Current -> A'  MoveJoint
A' -> A        MoveLinear
Grip
A -> A'        MoveLinear
A' -> B'       MoveJoint
B' -> B        MoveLinear
Release
B -> B'        MoveLinear
B' -> HOME     MoveJoint
```

## B to A

```text
Current -> B'  MoveJoint
B' -> B        MoveLinear
Grip
B -> B'        MoveLinear
B' -> A'       MoveJoint
A' -> A        MoveLinear
Release
A -> A'        MoveLinear
A' -> HOME     MoveJoint
```

HOME, in degrees, is exactly:

```text
[0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
```

`PickPlaceTask` represents both directions with one route containing a source station/approach and destination station/approach. It uses MoveJoint only for long transfer legs and MoveLinear only for local station approach/retract legs.

## Station/approach validation

The pure domain validator applies the existing rules independently to A/A' and B/B':

- approach Z is at least 10 mm above the station;
- maximum X/Y offset is 8 mm;
- maximum wrapped RPY difference is 5 degrees.

Validation does not access hardware or the taught-point filesystem.

## Completion and failure

A ROS motion service response is not physical arrival. MoveJoint completion requires the service handling plus fresh direct-KORD joint arrival. ROS `/joint_states` fallback cannot satisfy the direct-KORD automated-motion gate. MoveLinear similarly waits for the existing physical pose-arrival conditions as well as service handling.

The task stops at the first failed or aborted step and reports that exact step. It does not retry, continue later steps, or introduce automatic recovery/HOME motion after failure. Software ABORT is not an emergency stop and does not claim to cancel motion already accepted by the robot controller.

The gripper continues using digital output 1 for Grip and output 2 for Release with the existing pulse, settle, timeout, and error behavior. Command completion alone does not prove a product was physically gripped.

## Start-pose gate (roadmap phase 1, pending physical validation)

Because MoveJoint is not motion planning, an automated cycle only starts when the
robot is within `START_POSE_TOLERANCE_DEG` (3.0°, max joint error) of HOME or of the
source approach pose (A' for A → B, B' for B → A). Otherwise the start (or MQTT
arming) is refused and the operator must bring the robot to HOME first.
