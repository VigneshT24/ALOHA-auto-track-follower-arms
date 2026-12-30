# ALOHA auto-track follower arms

Object tracking and coordinated manipulation for the Mobile ALOHA platform. The project combines a ROS 2 perception and MoveIt planning pipeline for physical follower-arm tracking with an interactive MuJoCo simulation for developing dual-arm manipulation before hardware deployment.

- [Offline MuJoCo simulation](#offline-mujoco-simulation) — try coordinated tracking, pick-and-place and [bidirectional tabletop handoffs](#tabletop-handoff-demo) without access to the robot.
- [Development checklist](#simulation-development-roadmap) — see what works in MuJoCo and what still needs hardware verification.
- [Physical robot integration](#project-status) — hardware project status, ROS setup, perception, planning and execution instructions.

## Offline MuJoCo simulation

The simulator in [`sim/`](sim/) approximates the lab's Trossen Robotics Mobile ALOHA setup using the two VX300S follower arms at their measured 0.9652 m base separation, D435i wrist camera models, elevated arm supports and selectable gripper geometry.

**Choose a destination once, and the arms coordinate the delivery.** If the carrying arm can reach the virtual hand, it delivers the vial directly. If only the opposite arm can reach it, the arms use the table midpoint to transfer the vial. Both directions have been demonstrated in MuJoCo. Physical verification is pending.

The simulator runs locally without ROS, camera input or access to the physical robot. It models frictional grasping and constant-height transport. The longer-term goal is to use MuJoCo as a dashboard synchronized with real-world perception and arm feedback.

### Simulation setup

From the repository root on Ubuntu or WSL2:

```bash
sim/setup.sh
```

The setup script creates a Python virtual environment, installs dependencies, downloads the pinned [MuJoCo Menagerie ALOHA model](https://github.com/google-deepmind/mujoco_menagerie/tree/main/aloha) (BSD-3-Clause), and runs the simulation regression tests. Python 3.10 is supported, with MuJoCo pinned to 3.17.0. Interactive runs require a working graphical display.

The regression suite loads the 12 V22E4 STL files in [`sim/assets/v22e4/`](sim/assets/v22e4/). Include this directory when copying the simulator to another machine.

### Coordinated pick-and-place

```bash
# Coordinated manipulation with the lab's CAD-based V22E4 gripper
sim/.venv/bin/python sim/aloha_sim.py --arm coord --grasp --gripper v22e4

# Coordinated manipulation with the original Menagerie gripper
sim/.venv/bin/python sim/aloha_sim.py --arm coord --grasp

# Individual arm manipulation
sim/.venv/bin/python sim/aloha_sim.py --arm left --grasp --gripper v22e4
sim/.venv/bin/python sim/aloha_sim.py --arm right --grasp --gripper v22e4

# Speed up the simulation for a demonstration
sim/.venv/bin/python sim/aloha_sim.py --arm coord --grasp --gripper v22e4 --demo-speed 3
```

The `--gripper` option accepts `menagerie` (default) or `v22e4`. The V22E4 model uses CAD meshes for the servo, rails, jaws, fingers and tips on both arms. The `--demo-speed` option accepts 1, 2 or 3 and increases the simulation steps per rendered frame during startup and grasp cycles. Use 1 for normal operation.

#### Interaction sequence

1. Both arms begin in the elevated `REST` pose and smoothly unfold into `READY` while the small blue vial starts at the center of the table. In single-arm mode, the selected arm performs the startup transition.
2. Left-click and drag the vial into the desired pickup position, then release it. The controller selects a reachable arm and locks further vial dragging during manipulation.
3. The arm moves to the hover pose, opens its fingers, descends, grasps the vial through physical contact and lifts it.
4. A movable virtual hand appears with a red dot marking its palm center. The arm holds the lifted vial while waiting for a destination.
5. Drag the hand to the final destination and release it. Hold it steady for 0.5 seconds of simulation time. In `--arm coord` mode, either arm's workspace is available. In single-arm mode, the destination must be within the selected arm's reach.
6. Before each delivery leg, the planner checks horizontal transport, vertical lowering, retreat and a return to `READY`. Once the first leg is accepted, the hand disappears and the red dot stays at the final destination.
7. The carrying arm transports the vial at a constant height, lowers it vertically, releases it and retreats. For a cross-table delivery, the receiving arm completes the second leg using the saved destination.
8. After the final placement is verified and the delivering arm returns to `READY`, the controller unlocks the vial. Drag and release it again to start another cycle.

The window title and terminal report the current manipulation stage. A failed placement or unsafe carrying condition stops the cycle and keeps the object locked.

#### Tabletop handoff demo

Run the coordinated V22E4 command above. Drag the vial about 33 cm inward from the left base. After the left arm lifts it, drag the virtual hand about 33 cm inward from the right base and release it. The window title should show **Hold still for a tabletop handoff**. Swap sides to try the reverse direction.

1. The first arm places the vial at world XY `(0.4826, 0.0)` m, releases it and parks at `READY`.
2. The controller verifies that the vial is upright, stationary, touching the table and within 15 mm of the midpoint. The receiving arm picks it up at its measured position to account for placement error.
3. The receiver delivers the vial to the red dot. If it cannot plan a clear delivery and return, the hand reappears so you can select another destination within the receiver's reach while it holds the vial.

The planner first checks a direct return to `READY` from above the drop. If that route fails, it tries retracting toward the arm's own base at the retreat height before folding and centering the waist. This avoids sending the receiving arm back to the midpoint after delivery.

The midpoint is 482.6 mm from each base. Only a coordinated transfer can use the 15 mm handoff area beyond the normal 450 mm forward cutoff. The center remains unavailable for user-selected pickups and final destinations.

### Viewer controls

| Control | Action |
| --- | --- |
| Left-click and drag | Reposition the vial or virtual hand when available |
| Arrow keys | Orbit and tilt the camera |
| Mouse wheel / two-finger touchpad scroll | Zoom towards the surface under the cursor |
| `+` or `=` / `-` | Zoom in / out |
| Home | Reset the camera view |
| M | Toggle measurement mode |
| Left-click twice in measurement mode | Select two surface points and display their separation |
| 1 / 2 | Open / close the left gripper |
| 3 / 4 | Open / close the right gripper |
| Esc | Close the viewer |

Measurement mode shows two yellow markers, a connecting line, the 3D straight-line distance and signed world-axis X, Y and Z differences in millimetres. The selected points follow their respective bodies as they move. A third click starts a new measurement. Press M again to resume object dragging.

Manual gripper commands and vial dragging are disabled during the startup transition and when an automatic grasp cycle locks the vial.

### Tracking-only modes

Omit `--grasp` to follow the vial at hover height.

```bash
sim/.venv/bin/python sim/aloha_sim.py --arm left
sim/.venv/bin/python sim/aloha_sim.py --arm right
sim/.venv/bin/python sim/aloha_sim.py --arm coord
sim/.venv/bin/python sim/aloha_sim.py --arm coord --gripper v22e4
sim/.venv/bin/python sim/aloha_sim.py --arm right --native-viewer
```

The custom viewer supports vial dragging and measurement tools. The optional `--native-viewer` flag opens the standard MuJoCo interface and is available for tracking-only runs.

The hover planner uses Cartesian waypoints with a 0.250 m minimum height for the gripper-link origin in its base frame, plus a 5 mm command margin. Simulation gravity compensation reduces sag on the active arm.

The forward cutoff is 0.450 m from each base, and the radial XY workspace is 0.15–0.50 m. In world coordinates, the left arm tracks up to X = 0.450 m and the right arm tracks from X = 0.5152 m. Both arms hold in the uncovered gap.

In coordination mode, the outgoing arm returns to `READY` before the incoming arm moves. Exiting reach stops tracking immediately. Starting or resuming tracking requires 120 ms of continuous reachability. If return IK fails, the outgoing arm can retrace its prior commands.

### Static support and REST pose preview

Inspect the support fit and measure model dimensions with the arms stationary in `REST`:

```bash
PYTHONPATH=sim sim/.venv/bin/python - <<'PY'
import time
from aloha_sim import REST, build, start, drag_viewer

model, data = build('coord', 'v22e4')
start(model, data, pose=REST)

with drag_viewer(model, data) as window:
    while window.is_running():
        window.sync()
        time.sleep(0.016)
PY
```

Press M to measure the support and controller enclosure. The preview holds the model at the selected joint configuration for visual inspection.

### Headless simulation tests and demos

```bash
# Tabletop vial handoff in both directions with V22E4 grippers
sim/.venv/bin/python sim/handoff_demo.py

# Tracking-only demonstrations with arm switching
sim/.venv/bin/python sim/aloha_sim.py --arm coord --headless
sim/.venv/bin/python sim/aloha_sim.py --arm coord --gripper v22e4 --headless

# Simulated grasping and placement with scripted destination coordinates
# The standalone grasp demo uses the Menagerie gripper
sim/.venv/bin/python sim/grasp_demo.py --arm left
sim/.venv/bin/python sim/grasp_demo.py --arm right

# Custom pickup and destination in world-frame metres
sim/.venv/bin/python sim/grasp_demo.py --arm left --pick 0.33 0.0 --drop 0.38 0.12

# Regression suite
sim/.venv/bin/python -m pytest sim/test_sim.py -q

# Only the V22E4 CAD and handoff checks, with placement errors printed
sim/.venv/bin/python -m pytest sim/test_sim.py -q -k v22e4 -s
```

The handoff demo runs left-to-right and right-to-left transfers. It checks that each arm returns to `READY`, verifies the vial is upright and stationary on the table, and prints the placement error in millimetres after each leg.

The regression suite checks that both arms use the V22E4 CAD jaws and runs the same scripted transfer in each direction. It checks the midpoint and final placement against a 15 mm XY tolerance after the arm parks. Other tests cover joint limits and forward kinematics, coordinate mapping, reach cutoffs, REST-to-READY startup, tracking switches, interrupted motion, stationary hand-target confirmation, and repeatable coordinated pick-and-place.

### Simulation code organization

| File | Responsibility |
| --- | --- |
| [aloha_sim.py](sim/aloha_sim.py) | Model setup, arm kinematics, startup, hover trajectories, coordination and interactive viewer |
| [grasp_demo.py](sim/grasp_demo.py) | Cartesian approach, physical-contact grasp, lift, transport, placement and return-path validation |
| [handoff_demo.py](sim/handoff_demo.py) | Scripted tabletop handoffs in both directions with placement and parking checks |
| [hand_target.py](sim/hand_target.py) | Virtual hand geometry, timestamped XY observations and stationary-target confirmation |
| [gripper_v22e4.py](sim/gripper_v22e4.py) | V22E4 CAD meshes, collision geometry and URDF-based jaw dynamics |
| [camera_d435.py](sim/camera_d435.py) | Wrist camera geometry and approximated mounts |
| [arm_support.py](sim/arm_support.py) | Elevated support geometry and positioning |
| [assets/](sim/assets/) | Local CAD-derived meshes |
| [test_sim.py](sim/test_sim.py) | Simulation regression tests |

### Simulation development roadmap

**Phase 1 — Offline simulation complete**

- [x] ~~Integrate the elevated arm supports, adjust `REST` and automate the transition to `READY`.~~
- [x] ~~Select a reachable arm, grasp the vial and deliver it to a virtual hand target.~~
- [x] ~~Implement tabletop handoffs in both directions. Verify the vial at the midpoint, park the first arm before the receiver approaches, and return the receiver to `READY` on its own side.~~
- [x] ~~Replace the provisional V22E4 jaw geometry with CAD meshes and add both handoff directions to the regression suite.~~

**Phase 2 — Physical Mobile ALOHA integration**

The platform has two follower arms, two leader arms, an overhead RealSense D435i camera (`cam_high`) and two D435i wrist cameras. The overhead camera will provide object and hand detections. The wrist cameras may support future grasp refinement.

#### First lab visit after January 4, 2027

- [ ] Print one elevated support and check its fit around the Interbotix controller box before printing the second. Verify how both arms sit in `REST`.
- [ ] Remount `cam_high` with its optical axis perpendicular to the tabletop, then redo the extrinsic calibration between the camera and the left arm's base.
- [ ] Measure both grippers from the same mounting reference to the grasp center and lowest fingertip. Verify jaw opening, vial overhang and the conversion from motor angle to actual jaw gap.

#### Hardware validation and integration

- [ ] Validate each arm independently. Resolve the left shoulder reference issue, measure right-arm accuracy over repeated moves, and verify startup, return to rest and detector shutdown.
- [ ] Calibrate each arm's grasp point and closing command. Test pickup, lift, transport and upright placement with each arm at the midpoint.
- [ ] Verify the tabletop handoff on hardware in both directions. Check midpoint reach and clearance, upright placement, the first arm parking before the receiver approaches, and the receiver's return to `READY`.
- [ ] Connect overhead object and hand detections to the manipulation controller through ROS. Display calibrated targets and physical joint feedback in MuJoCo.
- [ ] Test repeated camera-guided deliveries, including direct placement, handoffs and recovery from rejected targets.

The existing manipulation code separates target selection and motion execution. Use the physical tests to refine the simulation's contact friction and actuator response, then rerun the grasp and handoff checks.

### Current simulation model limits

- The vial has a 30 mm body diameter, 45 mm height and 40 g simulated mass. It is grasped by frictional contact. Mouse repositioning sets its initial pose directly, and the virtual hand is a non-colliding XY destination target.
- Transport uses constant-height Cartesian waypoints, sampled collision checks, and a 6 mm height-loss tolerance. Return paths are screened against the table, other arm and placed vial. Continuous collision planning and experimental hardware validation remain future work.
- The V22E4 model uses CAD-derived geometry and URDF jaw mass and inertia. Both arms currently use a provisional 198.6 mm grasp offset and a 16 mm simulated finger travel target. The rigid finger model approximates the flexible printed fingers.
- The extra 10 mm of hover and lift clearance is a temporary simulation setting. Physical clearance depends on the mounted grippers, the held vial and the measured tabletop height.
- The D435i camera enclosures and mounts approximate the physical hardware. Camera perception and calibration are outside the current simulation.
- The elevated supports are visual-only meshes. Their printed fit, load-bearing behavior and physical contact with the arms remain unverified.
- The simulated shoulder uses a single actuator and does not reproduce the physical joint-reference and dual-motor issues described in the hardware status section below.

## Project status

**Work in progress. This is a development snapshot, not a finished robot application.**

The physical hardware application uses YOLO-based following for the left and right follower arms, an overhead RealSense camera and MoveIt. The detector estimates an object's position, maps it into the selected arm's base frame, and asks the planner for a reachable pose. The planner compares grasp orientations and IK solutions, scores the resulting paths, and displays or executes the selected path. Current hardware testing focuses on following a toy vehicle at a fixed height.

- **Left follower:** tracking operated in earlier testing. Current testing is blocked by a shoulder reference/calibration issue on our hardware. The folded physical pose reports shoulder encoder positions outside the configured joint range, so the planner refuses to execute. The software is intended to be reusable on a correctly configured ALOHA arm, but that has not yet been verified on another robot.
- **Right follower:** movement and repeated-target following have worked in testing, but accuracy has drifted across successive target moves. Return-to-rest has also failed, including an earlier path that lowered the end effector toward the table. The latest code adds an upward/inward retreat and clearance checks; extended hardware validation is still pending.
- **Detector shutdown:** Ctrl+C is intended to request rest before the detector exits. Earlier testing found that this worked during motion but could fail after the arm settled. Both cases still need a complete hardware retest with the current code.

These issues remain open. A successful preview or one successful movement does not establish that the full tracking and shutdown sequence works reliably.

## What is included

```text
src/
  aloha_follow_planner/          
  aloha_tracking_perception/   
  follower_left_moveit_config/
  follower_right_moveit_config/
  aloha/                     
  interbotix_xs_driver/       
  interbotix_ros_core/       
  interbotix_ros_manipulators/ 
  interbotix_ros_toolboxes/    
models/yolov8m.pt        
sim/                         Offline MuJoCo simulation
requirements-yolo.txt       
diagnostics/                  
reference/                     
```

The Interbotix directories are source snapshots with local changes, not Git submodules. Their original licenses are retained. Upstream URLs, revisions and the local modification list are recorded in `reference/upstream_versions.txt`. The documents in `reference/` describe earlier stages and can contain superseded settings; use this README and the current source for the present behavior.

## Environment and dependencies

The development system uses Ubuntu 22.04, ROS 2 Humble and system Python 3.10. Required software includes:

- MoveIt 2 **with `moveit_py`**, `moveit_configs_utils`, OMPL and RViz.
- The Interbotix X-Series SDK, messages, driver, arm control and ALOHA VX300S descriptions.
- Dynamixel Workbench and its dependencies for the driver.
- The ROS RealSense driver, `cv_bridge`, OpenCV, NumPy and PyYAML.
- PyTorch and Ultralytics for inference. CUDA is optional but HIGHLY recommended; install a PyTorch build appropriate for the machine.
- `colcon` and the usual ROS build tools. Offline tests also use pytest and SciPy.

`requirements-yolo.txt` covers inference dependencies only. It does not install ROS, MoveIt, the camera driver or Interbotix software, and it is not a pinned environment lockfile.

Use a Python 3.10 environment that can import the system ROS packages. An unrelated Conda environment can put a different Python interpreter ahead of ROS and prevent the planner from starting. Our commands use `/usr/bin/colcon` and explicitly select `/usr/bin/python3` for CMake packages.

A clean-machine installation from this snapshot has **not** been validated yet. Install the platform dependencies before building; copying this repository alone is not a complete system installation.

## First Step

Clone the repo of all its content:
```bash
git clone https://github.com/VigneshT24/ALOHA-auto-track-follower-arms.git
```

## Existing Interbotix installation or bundled source?

This choice depends on the software already installed, not the computer brand. A System76 machine does not need different project code.

### Reuse an existing installation

Keep the existing workspace intact and source it as an underlay. Build the project packages in this repository as a separate overlay. This avoids copying files over the existing installation.

The example below assumes the existing workspace is `~/interbotix_ws`. Change that path if necessary. This builds the bundled `aloha` package in the overlay because the bringup launches use its camera and follower mode configuration; it does not rebuild the bundled Interbotix driver trees.

Before using this option, compare the installed robot descriptions and driver against `reference/upstream_versions.txt`. In particular, this snapshot contains local changes to the description's `urdf/control.urdf.xacro`, driver/SDK build files and ALOHA configuration. Reusing an incompatible underlay has not been tested. Preserve your own camera and motor configuration when adapting the overlay.

```bash
# Run in a fresh terminal, outside Conda.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash
source ~/interbotix_ws/install/local_setup.bash

cd ~/ALOHA-auto-track-follower-arms
/usr/bin/colcon build \
  --base-paths src/aloha src/aloha_follow_planner \
    src/aloha_tracking_perception \
    src/follower_left_moveit_config src/follower_right_moveit_config \
  --packages-select aloha aloha_follow_planner aloha_tracking_perception \
    follower_left_moveit_config follower_right_moveit_config \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

### Build the bundled Interbotix source

Use this path when setting up a separate source workspace or when deliberately testing the recorded Interbotix versions. Do not copy these directories into another workspace that already contains packages with the same names.

After installing the external dependencies listed above, the following builds the packages used by the dedicated follower bringups. It intentionally selects the arm stack rather than every unrelated example and mobile-base package in the upstream snapshots. The bundled ALOHA package also declares dependencies for its broader mobile-base application; those applications are outside these follower-only instructions.

```bash
# Run in a fresh terminal, outside Conda; do not source another Interbotix workspace.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
source /opt/ros/humble/setup.bash

cd ~/ALOHA-auto-track-follower-arms
/usr/bin/colcon build --base-paths src \
  --packages-select \
    interbotix_common_modules interbotix_xs_modules \
    interbotix_xs_msgs interbotix_xs_driver interbotix_xs_sdk \
    interbotix_xsarm_descriptions interbotix_xsarm_control \
    aloha aloha_follow_planner aloha_tracking_perception \
    follower_left_moveit_config follower_right_moveit_config \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

This build path is provided for review and still needs clean-machine verification. Some upstream submodule directories in the snapshot are unpopulated; the commands above require external dependencies such as Dynamixel Workbench to be installed separately. Do not assume that running `git submodule update` on this repository will restore the upstream repositories' submodules.

Neither build command overwrites the original source workspace. Sourcing the new overlay makes its built packages take precedence in that shell. Use a fresh shell with only the old workspace sourced to return to the old installation.

## Configure the robot before running

The saved configuration describes our lab. Review these files for another setup:

| File | Setting to check |
| --- | --- |
| `src/aloha/config/rs_cam.yaml` | Overhead camera serial under `/cam_high/camera` |
| `src/aloha/config/follower_modes_left.yaml` | Left serial device, operating mode and motor profiles |
| `src/aloha/config/follower_modes_right.yaml` | Right serial device, operating mode and motor profiles |
| `src/aloha_tracking_perception/aloha_tracking_perception/calibration_candidate.yaml` | Camera-to-left-base calibration |
| `src/aloha_tracking_perception/aloha_tracking_perception/lab_workspace.yaml` | Lab workspace settings |
| `src/aloha_tracking_perception/aloha_tracking_perception/target_once.py` | Right-base separation and mapping in `map_target()` |
| `src/aloha_follow_planner/config/path_scoring.yaml` | Scoring and execution limits |

The current port names are `/dev/ttyDXL_follower_left` and `/dev/ttyDXL_follower_right`. Set up the appropriate device aliases or change the configuration to match the actual devices. Disconnect Dynamixel Wizard before starting ROS hardware bringup.

Both bringups set `load_configs=false`. They expect an already configured robot; they do not install or repair the saved EEPROM motor configuration. Normal SDK startup still initializes operating modes, calibrates shadow offsets as configured, and enables torque. **Bringup is a real hardware operation, even when the planner is in preview mode.**

Rebuild affected packages after changing source configuration, then source the overlay again in every terminal you restart.

## Coordinates and following behavior

All target coordinates are in metres. Detection is converted into the **left arm's base frame** first. The current target mapping is:

```python
# Left follower
x_target = x_left_base
y_target = y_left_base
z_target = 0.300

# Right follower: lab approximation for facing, aligned bases
x_target = 0.9652 - x_left_base
y_target = -y_left_base
z_target = 0.300
```

The right mapping assumes equal base heights, 180-degree relative yaw and separation along left-base X. Measure and replace this approximation for another robot. The table-centred workspace output is for visualization; it is not the arm target input.

`Z = 0.300 m` is an **absolute height in the arm base frame**, not a 30 cm offset above the detected object. Detected Z does not change the requested target height. Camera depth still contributes to estimating the object's base-frame position. The shared planner also enforces the fixed target Z.

The router accepts a fresh, single valid car/truck/train detection. It waits for the current plan to finish, then submits the latest target if it has moved at least 2 cm in XY. This is sequential object following, not continuous visual servoing or immediate replanning while the arm moves. Ambiguous or missing detections can prevent another target from being sent.

Only run one arm's detector/converter stack at a time with these commands. The two launches share perception node names and topics. Simultaneous dual-arm tracking has not been configured or validated.

## Run one arm

Start with preview. The commands below assume the repository is at `~/ALOHA-auto-track-follower-arms` and the build has succeeded.

### Environment in every terminal

For the existing-installation build, run:

```bash
source /opt/ros/humble/setup.bash
source ~/interbotix_ws/install/local_setup.bash
source ~/ALOHA-auto-track-follower-arms/install/local_setup.bash
```

For the bundled-source build, omit the middle line. Do not source the old nested perception workspace after this overlay, because that can select the old package instead of this copy.

### Right follower: preview

**Terminal 1 — right arm and overhead camera**

```bash
ros2 launch aloha_tracking_perception right_tracking_bringup.launch.py
```

**Terminal 2 — planner, hardware execution disabled**

```bash
ros2 launch follower_right_moveit_config run_planner.launch.py \
  execute_motion:=false
```

**Terminal 3 — RViz trajectory preview**

```bash
ros2 launch follower_right_moveit_config moveit_rviz.launch.py
```

**Terminal 4 — detector and target publisher**

```bash
ros2 launch aloha_tracking_perception truck_target_right.launch.py \
  model:="$HOME/ALOHA-auto-track-follower-arms/models/yolov8m.pt" \
  preview_only:=false
```

### Left follower: preview

The current left shoulder reference issue must be resolved before hardware execution. These are the equivalent launch commands for a correctly configured left arm.

**Terminal 1 — left arm and overhead camera**

```bash
ros2 launch aloha_tracking_perception left_tracking_bringup.launch.py
```

**Terminal 2 — planner, hardware execution disabled**

```bash
ros2 launch follower_left_moveit_config run_planner.launch.py \
  execute_motion:=false
```

**Terminal 3 — RViz trajectory preview**

```bash
ros2 launch follower_left_moveit_config moveit_rviz.launch.py
```

**Terminal 4 — detector and target publisher**

```bash
ros2 launch aloha_tracking_perception truck_target_once.launch.py \
  model:="$HOME/ALOHA-auto-track-follower-arms/models/yolov8m.pt" \
  preview_only:=false
```

Despite the historical `truck_target_once` filename, the current router can publish successive targets after completion.

### What the two flags mean

| Planner `execute_motion` | Detector `preview_only` | Result |
| --- | --- | --- |
| `false` | `true` | Log/publish preview targets; no target reaches the planner's normal target topic |
| `false` | `false` | Plan and display the selected trajectory; no planner motor commands |
| `true` | `false` | Plan and execute on the selected arm when a valid target arrives |

For RViz path preview, use **planner false, detector false** as shown above. Detector `preview_only=true` is useful for inspecting coordinate mapping alone.

Open RViz before starting the detector so it is ready for the first plan. RViz does not locate the truck: the detector and coordinate converter do that. The planner publishes the resulting trajectory. The preview display uses `/follower_right/display_planned_path` or `/follower_left/display_planned_path` and receives its robot description through the RViz launch.

This preview uses real joint feedback and the real camera. It is not a Gazebo simulation. To execute after reviewing a preview, stop the detector, restart Terminal 2 with `execute_motion:=true`, then restart the detector with `preview_only:=false`. This computes a new plan from the current state; it does not approve and replay a stored preview. Movement can start as soon as a valid detection is received. RViz is optional during execution.

## Planning and execution

The shared planner evaluates A–D orientation candidates with multiple IK seeds and selects the lowest-scoring successful path found within its planning budget. This is a bounded search, not a guarantee of the globally best path.

The score combines weighted joint travel, maximum excursion, joint-limit margins and estimated static shoulder/elbow gravity moments from the URDF. It is a heuristic for comparing paths. It does not measure servo strain or predict overload reliably.

Execution publishes monitored `JointGroupCommand` setpoints to the Interbotix SDK. It does **not** use a connected MoveIt `FollowJointTrajectory` hardware controller. The included MoveIt controller configuration alone does not provide that bridge; use the planner's `execute_motion` flag for this implementation.

Current shared defaults in `path_scoring.yaml` are:

| Setting | Value |
| --- | --- |
| Nominal tracking speed | 0.08 rad/s |
| Command period | 0.1 s |
| Tracking pause error | 0.06 rad |
| Tracking hard error limit | 0.08 rad |
| Final waypoint tolerance | 0.035 rad, about 2 degrees |
| Final convergence timeout | 20 s |
| Execution timeout | 240 s |

The controller allows intermediate tracking lag rather than stopping at every sample. Its path clock can pause while the arm catches up, so physical motion may take longer than the nominal RViz animation. Servo profiles also affect motion. Increasing YAML profile values alone does not remove the planner's speed limit.

Motor faults, stale feedback and stalls stop execution and can latch a failed state. There is no automatic fault reset or torque re-enable. A target that cannot be planned is handled separately as a rejected target. Resolve a hardware/execution fault before restarting the planner and detector.

Collision checks cover the robot and modeled scene only. The detected toy, nearby people, cables, the other arm and arbitrary table objects are not automatically added as obstacles. Fixed target height is not a guarantee of physical fingertip or swept-path clearance.

## Ctrl+C and return to rest

With bringup and planner still running, pressing Ctrl+C **once in the detector terminal** stops new target publication and requests priority rest. The router keeps its ROS context alive while it waits for the planner's matching rest result, for up to 300 seconds.

The current rest code first attempts an upward/inward retreat, then a checked fold toward a rest pose inset from the configured limits. It includes collision, clearance, feedback and motor-health checks. A failed check prevents further planned commands; it does not force the fold through an obstacle or clear a motor fault.

Wait for the reported rest result before stopping the planner or bringup. This behavior is still experimental, particularly when requested after the arm has settled. Do not treat Ctrl+C as a verified emergency stop or a guaranteed successful rest maneuver.

- With planner execution disabled and detector `preview_only=false`, rest is planned/displayed without motor commands.
- With detector `preview_only=true`, no rest request is made.
- A second Ctrl+C abandons the detector's wait; it is not a guaranteed physical stop.
- Stopping the planner does not command a return to rest or torque-off. The motors may retain their last goal.
- Restart the planner and detector before tracking again after a rest request.

## Teleoperation (lab demos)

Two leader arms (WX250S) drive the two followers directly. This is separate from the tracking project and is used for demos. Run the commands from the repository root in a fresh shell (after building, see above) and keep **both terminals open**.

0. One-time: `/usr/bin/python3 -m pip install --target "$HOME/.local/aloha-np1" --no-deps modern_robotics` (needed by the Interbotix arm module). Use NumPy 1.x (`numpy==1.26.4`) in that same folder with `PYTHONPATH` as shown below if the system has NumPy 2.
1. Plug in the four Dynamixel adapters. They need stable names (`/dev/ttyDXL_{follower,leader}_{left,right}`): see `udev/99-aloha.rules.example`.
2. Terminal 1, bringup (bench rig: no mobile base, joystick, cameras or gravity compensation):

   ```bash
   unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
   source /opt/ros/humble/setup.bash && source install/local_setup.bash
   export PYTHONPATH=$HOME/.local/aloha-np1:$PYTHONPATH
   ros2 launch aloha aloha_bench.launch.py
   ```

3. Terminal 2, once all four drivers report "up":

   ```bash
   ros2 run aloha dual_side_teleop.py
   ```

   It checks every arm against its motor limits (and refuses to start, without moving anything, if one reads outside them), moves all four arms to the start pose, then waits for both leader grippers to close and starts copying.
4. **To stop:** press Ctrl+C in Terminal 2 and **wait for "Followers at rest. Safe to stop the bringup."** (about 16 s; the followers fold down smoothly). Only then press Ctrl+C in Terminal 1. The driver turns torque off when it exits, so stopping the bringup first lets the followers drop.

Notes:

- Support the leaders while they move to the start pose.
- If the teleop script hangs after Ctrl+C, the bringup was probably already stopped; support the followers by hand.
- Gravity compensation (`-g`) needs the `interbotix_gravity_compensation` package, which is not part of this repository.
- If one joint moves the opposite way on a leader or a follower, a servo was probably mounted the other way round. Compare Drive Mode against the config YAML (`aloha_wx250s*.yaml`, `aloha_vx300s.yaml`) rather than flipping signs in code. `aloha_wx250s_left.yaml` is an example (the left leader's wrist angle is reversed).

## Tests and diagnostic tools

Run package tests after building and sourcing the selected environment:

```bash
cd ~/ALOHA-auto-track-follower-arms
/usr/bin/colcon test \
  --packages-select aloha_follow_planner aloha_tracking_perception
/usr/bin/colcon test-result --verbose

/usr/bin/python3 -m pytest diagnostics/test_left_supported_test.py -q
```

The original development workspace reported 125 passing package tests and two skipped ROS integration tests because that test environment could not create the required network sockets. These results predate a clean build of this copied repository. Unit and geometry tests do not replace hardware validation.

`diagnostics/run_left_supported_test.py` is a lab-specific one-target recording harness. It still references the original workspace/model layout and should be adapted before use elsewhere. It is not the normal tracking entry point. Its `--execute` option authorizes hardware movement; do not use it to bypass the unresolved left shoulder bounds check.

## Remaining work

- Establish the correct left shoulder reference and retest on healthy hardware.
- Resolve and measure right-arm target error across repeated moves.
- Verify the rest path and detector shutdown both during motion and after settling.
- Validate fresh installation, dependency versions and the existing-underlay option.
- Review package metadata, project licensing and model redistribution before release. The perception package currently has an unspecified license; upstream components retain their own licenses.

No automatic calibration repair, fault clearing or motor-limit widening is part of this project.

## Credits
Robotics & Explainable AI Lab
* PI: Mingyu Cai
* Vignesh Thondikulam
* Anthony Martinez
* Nathan Chen
* Kamren James
* Edmond Agopian
