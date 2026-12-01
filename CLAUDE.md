# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Context

YOLO-based object following for the left/right Mobile ALOHA follower arms (ViperX/VX300S, Dynamixel, Interbotix SDK) with an overhead RealSense and MoveIt. Undergraduate lab project; a development snapshot, not a finished app. Ubuntu 22.04, ROS 2 Humble, system Python 3.10. Pushing to `main` is not wanted unless the user asks.

Left shoulder status (master ID 2 + shadow ID 3). Originally: hardware error 32 (overload; 12.0 V measured, so not over-voltage), ID3 `Secondary_ID` = 255, and ID2/ID3 1031 counts apart and outside the joint range at rest. The students had swapped servos between arms, the likely but unproven cause. Repaired 2026-11-24: ID3 `Secondary_ID` = 2 and both horns refit; at rest ID2 = 837, ID3 = 839 (below the 841 minimum, inside the planner's 0.05 rad start tolerance). ID3 `Homing_Offset` is recalculated at each bringup (-5 last seen).

Last hardware run (2026-11-24, 14:52): 3 of 4 moves completed. The 4th ended with "Final goal did not converge": shoulder held 30 counts (0.046 rad) from goal for 20 s at `Present_Current` -448, against `waypoint_tolerance` 0.035. Cause not established (possibly load/friction with proportional-only position control; gains and ID3's current were not read). This latches a failure. An earlier run failed when IDs 6-9 dropped off the bus; cable re-seating and a power cycle happened together, so which fixed it is unknown. Return to rest is not confirmed.

Right arm: ID2 = 2732, ID3 = 1709 at a pose reported as rest, versus 823/828 reported earlier by the students. Likely misplaced horns, not confirmed. Do not use it as a reference.

`Homing_Offset`: on left ID2 a value of 2440 was stored but did not change the reading, while 1000 moved it by -1000 (Drive Mode 1, so a positive offset lowers the reading). Consistent with a +/-1024 limit in position mode. With `Secondary_ID` = 2, ID3 also obeys writes addressed to ID2 (seen with the LED), so set it to 255 before writing to ID2 alone.

How shadows work in the vendored driver (`src/interbotix_xs_driver/src/xs_driver.cpp`): goals are written only to the master ID; the shadow follows through its EEPROM `Secondary_ID`. `init_operating_modes()` runs on every bringup, independent of `load_configs`, and for `calibrate: true` sets the shadow's `Homing_Offset` so it matches the master. `load_configs=false` means the YAML register values (including `Secondary_ID`) are never written.

## Delegation (Opus = supervisor)

The main session (Opus 5.5) plans, diagnoses, decides and reviews. It hands off work that needs no judgement:

| Work | Agent |
| --- | --- |
| Implementing an already-decided edit from a precise brief; running builds/tests | `editor` (Sonnet) |
| Finding files, grepping configs, summarising logs or docs, reading Dynamixel control-table values out of files | `scout` (Haiku) or built-in `Explore` |
| Hardware diagnosis, choosing a fix, anything touching motors, EEPROM, calibration or safety limits | Opus, never delegated |

Rules:
- Write the brief with exact files, the intended change and the verification command. The subagent reports; Opus reviews the diff before telling the user it's done.
- Subagents never commit/push, never talk to `/dev/ttyDXL_*`/`/dev/ttyUSB*`, never launch bringups or send motion.
- Don't delegate a one-line change or a single grep; it costs more than doing it.

## Hardware safety

- Ask before any command that writes to a servo (torque, goal position, EEPROM such as Homing Offset, ID, limits, reboot) or launches with `execute_motion:=true`. Reads are fine.
- Close Dynamixel Wizard before ROS bringup (one process per port).
- Motor faults latch; there is no automatic reset or torque re-enable in the planner.

## Build

Fresh shell, outside Conda (a Conda Python breaks the planner):

```bash
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
source ~/interbotix_ws/install/local_setup.bash   # omit when building the bundled Interbotix source
/usr/bin/colcon build \
  --base-paths src/aloha src/aloha_follow_planner src/aloha_tracking_perception \
    src/follower_left_moveit_config src/follower_right_moveit_config \
  --packages-select aloha aloha_follow_planner aloha_tracking_perception \
    follower_left_moveit_config follower_right_moveit_config \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
```

The bundled-source build (`--base-paths src` plus the `interbotix_*` packages) is in README.md.

## Test

```bash
/usr/bin/colcon test --packages-select aloha_follow_planner aloha_tracking_perception
/usr/bin/colcon test-result --verbose
/usr/bin/python3 -m pytest diagnostics/test_left_supported_test.py -q
# single test, no build needed:
/usr/bin/python3 -m pytest src/aloha_follow_planner/test/test_scoring.py -q -k <name>
```

## Run (one arm at a time; both stacks share node names and topics)

1. `ros2 launch aloha_tracking_perception {left|right}_tracking_bringup.launch.py`
2. `ros2 launch follower_{left|right}_moveit_config run_planner.launch.py execute_motion:=false`
3. `ros2 launch follower_{left|right}_moveit_config moveit_rviz.launch.py`
4. Detector: left `truck_target_once.launch.py`, right `truck_target_right.launch.py`, with `model:=$PWD/models/yolov8m.pt preview_only:=false`.

If `~/.local` has NumPy 2, it crashes ROS Humble's `cv_bridge` (`_ARRAY_API not found`) and segfaults `moveit_py` in the planner (exit -11 on the first target). In every terminal, after sourcing, put NumPy 1.26 first, e.g. `export PYTHONPATH=$HOME/.local/aloha-np1:$PYTHONPATH` (see README for creating it). Exit -11 of the planner or RViz after Ctrl+C is a shutdown crash, not this. The trajectory-preview RViz config shows nothing until the planner publishes a plan.

`execute_motion` (planner) × `preview_only` (detector): false/true = log targets only; false/false = plan and show in RViz; true/false = move hardware.

## Architecture

- **Perception** (`src/aloha_tracking_perception`): YOLO detection → camera-to-left-base transform (`calibration_candidate.yaml`) → target router. Every detection goes into the **left** base frame first; the right target is `x = 0.9652 - x_left, y = -y_left` (`map_target()` in `target_once.py`). Target Z is fixed at 0.300 m absolute in the base frame. The router sends a new target only after the current plan finishes and the object moved ≥2 cm.
- **Planner** (`src/aloha_follow_planner`, shared by both arms): tries orientation candidates A–D × IK seeds, scores paths (`scoring.py`: joint travel, excursion, limit margins, URDF gravity moments; weights in `config/path_scoring.yaml`), and executes by streaming monitored `JointGroupCommand` setpoints to the Interbotix SDK (`tracking.py`), **not** via a MoveIt FollowJointTrajectory controller. Rest/retreat logic: `rest_paths.py`, `rest_clearance.py`. `actuator_units.py` converts raw encoder counts to joint angles. The planner refuses to execute when current joints fall outside the limits by more than `start_bounds_tolerance`.
- **Per-arm config**: `src/aloha/config/follower_modes_{left,right}.yaml` (port, operating mode, profiles), `follower_{left,right}_moveit_config/config/joint_limits.yaml`, motor register config `interbotix_xsarm_control/config/aloha_vx300s.yaml`.
- **Vendored Interbotix trees** (`src/interbotix_*`) are local-modified snapshots, not submodules; changes are listed in `reference/upstream_versions.txt`. Docs in `reference/` may be stale; README and source are current.
