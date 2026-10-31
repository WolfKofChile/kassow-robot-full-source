# KR810 Control Project Instructions

## Project

This repository controls a real Kassow KR810 collaborative robot with an
OnRobot Quick Changer and 3FG25 gripper.

Ubuntu 22.04 and ROS 2 Humble are currently used.

## Safety rules

This repository controls real hardware.

- Never execute robot motion while analyzing or testing code.
- Never call MoveJoint or MoveLinear automatically.
- Never actuate the gripper automatically during repository work.
- Never publish MQTT events that could start a physical robot process.
- Never publish an MQTT event that could release a robot-motion interlock.
- Never change robot safety limits automatically.
- Never weaken APP ENABLE, confirmation, interlock, or direct-KORD gates.
- Never treat a ROS service response as proof of physical arrival.
- Physical robot arrival must be verified using realtime robot feedback.
- Software ABORT is not an emergency stop.
- APP ENABLE is only a software command gate.
- Preserve Teach Pendant and hardware safety behavior.
- Ask for explicit approval before any physical-motion test.
- Never weaken the phase-1 gates: continuous direct-KORD arrival gate, jog
  dead-man, start-pose gate (constants in settings/motion.py).
- Telemetry and visualization are observers only; they must never change
  control flow.
- Prove behaviour changes on the offline backend (python3 -m kr810_gui.offline,
  tests/test_offline_backend.py) before proposing a physical test, and never
  present offline results as robot measurements.

## Current motion policy

Motion planning / MoveIt is intentionally postponed.

Use:

- MoveJoint for long-distance transfer.
- MoveLinear for local approach/retract around pick/place points.

Four taught poses are used:

- A' = approach pose for station A
- A  = station A
- B' = approach pose for station B
- B  = station B

Forward A -> B:

Current -> A'  : MoveJoint
A' -> A        : MoveLinear
Grip
A -> A'        : MoveLinear
A' -> B'       : MoveJoint
B' -> B        : MoveLinear
Release
B -> B'        : MoveLinear
B' -> HOME     : MoveJoint

Reverse B -> A is symmetrical.

## HOME

HOME joint pose in degrees:

[0.0, 0.0, 0.0, 90.0, 0.0, 90.0, 0.0]

Do not change HOME unless explicitly requested.

## Realtime feedback

Direct KORD feedback is the preferred realtime source for:

- J1-J7
- physical target arrival
- realtime 3D model updates

Do not replace physical-arrival checks with ROS service completion.

## ROS 2

Important interfaces:

- /kr/system/state
- /kr/motion/move_joint
- /kr/motion/move_linear
- /kr/iob/set_digital_output

MoveJoint:
- TT_VEL
- speed in deg/s

MoveLinear:
- TT_VEL
- speed in mm/s

Do not introduce synthetic requested-duration calculations.

## Gripper

OnRobot 3FG25 currently uses the existing Kassow Program Tree /
digital-output integration.

Grip command completion does not automatically prove that a physical product
was successfully gripped.

## MQTT

Mosquitto runs locally on the Ubuntu machine.

Application MQTT configuration is provided through environment variables /
.env.local.

Do not hard-code passwords or credentials into source files.

Current lab-standard EXPORT/IMPORT flow (plain-text on topic MASTER):

operator arms EXPORT (or IMPORT) in the GUI
-> receive fresh, non-retained MASTER = CONVOFF (from ESP32 sensor)
-> robot A -> B (IMPORT: B -> A)
-> app publishes MASTER = CONVON only after successful physical completion

The JSON interlock chain (export_start -> export_ready -> item_at_station ->
conveyor_stopped -> robot_done -> export_done) is NOT wired in the current
application; see docs/MQTT_PROTOCOL.md.

The robot must never begin the automatic task before the required process
interlocks are satisfied.

## Robot taught-point data

Machine-specific taught points are runtime data, not source code.

They are stored outside the Git repository at:

~/.config/kr810_control/phase1_points.json

Do not reset, overwrite, regenerate, or delete this file unless explicitly
requested.
Repository tests must use temporary taught-point files and must not inspect the
real machine file.

## Development workflow

Before editing:

1. Read the relevant code.
2. Explain the root cause.
3. Identify the exact files/functions to change.
4. Make the smallest reasonable patch.
5. Preserve currently working robot behavior.
6. Run static/syntax checks.
7. Show git diff.
8. Do not run physical robot commands.

Application decisions live in kr810_gui/application/ (RobotApplication,
explicit process and MQTT state machines); ros_node.py is only the ROS binding.
Physical test procedures are in docs/EXPERIMENT_PLAN.md.

Read the existing contract tests before changing architecture or compatibility
surfaces. Final subsystem boundaries are documented in `docs/ARCHITECTURE.md`:
settings, MQTT, runtime data, ROS, KORD, robot controllers, tasks, UI, and
visualization each own their respective implementation details.

For bug reports include:

- severity: P0 / P1 / P2
- file
- class/function
- root cause
- impact
- proposed fix

## Git

main must represent a known working baseline.

Use feature branches for substantial work.

Do not create copied project directories such as:

v2
v3
final
final_fixed
final_fixed2

Use Git commits and branches instead.

Do not modify files in original_reference/ unless explicitly requested.
