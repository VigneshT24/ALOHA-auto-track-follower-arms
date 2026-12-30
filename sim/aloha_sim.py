"""Offline MuJoCo simulation of the two follower arms. No ROS and no hardware access."""
import argparse
import logging
import math
import time
from contextlib import contextmanager
from pathlib import Path

import mujoco
import numpy as np

from hand_target import HAND_GEOM_GROUP, VirtualHand, add_virtual_hand

logger = logging.getLogger(__name__)

MODEL = Path(__file__).parent/'third_party/mujoco_menagerie/aloha/aloha.xml'
ARM_SIDES = ('left', 'right')
JOINTS = ('waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate')
BASE_SEPARATION = 0.9652 # target_once.py map_target()
EXTRA_TRAVEL_CLEARANCE = 0.010  # Temporary 10 mm margin for simulation
TARGET_Z = 0.250 + EXTRA_TRAVEL_CLEARANCE
REST = (0.0, -1.165, 1.55, 0.0, -1.85, 0.0) # folded rest on the arm support
READY = (0.0, -0.96, 1.16, 0.0, -0.3, 0.0) # Menagerie neutral pose
GRASP = np.array([math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0]) # w x y z
MAX_VEL = 2.0
MAX_ACC = 3.0
JOINT_MARGIN = 0.05
REACH_MIN = 0.15
REACH_MAX = 0.50
MAX_FORWARD_X = 0.450
HANDOFF_XY = (BASE_SEPARATION / 2, 0.0)
HANDOFF_RADIUS = 0.015
TRACK_DEADBAND = 0.002
WAYPOINT_SPACING = 0.01
HOVER_MARGIN = 0.005
READY_HOLD = 0.5
COORD_REACH_DWELL = 0.12
PARK_POSITION_TOL = 0.02
PARK_VELOCITY_TOL = 0.08
PARK_SETTLE_NOTICE = 0.75
DOWN = np.array([0.0, 0.0, -1.0])
V22E4_CALIBRATION = {
    'left':  {'tcp_offset': [0.1986, 0.0, 0.0], 'closing_position': 0.016},
    'right': {'tcp_offset': [0.1986, 0.0, 0.0], 'closing_position': 0.016},
}


def build(tracking_side=None, gripper='menagerie'):
    if not MODEL.exists():
        raise SystemExit('Model not found. Run sim/setup.sh first.')
    spec = mujoco.MjSpec.from_file(str(MODEL))
    from camera_d435 import apply_d435_camera
    from arm_support import add_arm_supports

    add_arm_supports(spec, BASE_SEPARATION)
    apply_d435_camera(spec)
    if gripper == 'v22e4':
        from gripper_v22e4 import apply_v22e4_gripper
        apply_v22e4_gripper(spec)
    for side in ARM_SIDES:
        if gripper == 'v22e4':
            settings = V22E4_CALIBRATION[side]
            tcp_offset = settings['tcp_offset']
            closing_position = settings['closing_position']
        else:
            tcp_offset = [0.144, 0.0, -0.0035]
            closing_position = 0.018

        spec.body(f'{side}/gripper_link').add_site(
            name=f'{side}/grasp_tcp',
            pos=tcp_offset,
            size=[0.004],
            group=5,
        )
        spec.add_numeric(name=f'{side}/grasp_closing_position', data=[closing_position])
    for side, x in (('left', 0.0), ('right', BASE_SEPARATION)):
        spec.body(f'{side}/base_link').pos = [x, 0.0, 0.02]
    world = spec.worldbody
    world.add_light(pos=[0.5, 0, 2.5], dir=[0, 0, -1])
    # might need to update the table length to match real table length
    world.add_geom(name='table', type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.75, 0.5, 0.05], pos=[BASE_SEPARATION/2, 0, -0.0509], rgba=[0.6, 0.5, 0.4, 1])
    # Position target used by the tracking controller
    world.add_body(name='truck', mocap=True, pos=[0.45, 0, 0.0216])
    # Physical vial
    vial = world.add_body(name='vial', pos=[0.45, 0, 0.0216])
    vial.add_freejoint(name='vial_joint')
    # Vial body
    vial.add_geom(
        name='vial_body',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[0.015, 0.0175],
        pos=[0, 0, -0.005],
        rgba=[0.1, 0.4, 0.8, 1],
        mass=0.035,
        friction=[0.8, 0.005, 0.0001],
        contype=1,
        conaffinity=1
    )
    # Vial cap
    vial.add_geom(
        name='vial_cap',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[0.016, 0.005],
        pos=[0, 0, 0.0175],
        rgba=[0.15, 0.15, 0.15, 1],
        mass=0.005,
        contype=1,
        conaffinity=1
    )
    # Tracking marker
    vial.add_geom(
        name='truck_marker',
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[0.008, 0.0005],
        pos=[0, 0, 0.023],
        rgba=[1, 0.9, 0.05, 1],
        mass=0,
        contype=0,
        conaffinity=0
    )
    add_virtual_hand(world, BASE_SEPARATION / 2, -0.0009)

    if tracking_side is not None:
        # Compile gravity compensation into the active arm so its position
        # servos can hold the planned hover height under the gripper's weight.
        sides = ARM_SIDES if tracking_side == 'coord' else (tracking_side,)
        prefixes = tuple(f'{side}/' for side in sides)
        for body in spec.bodies:
            if body.name.startswith(prefixes):
                body.gravcomp = 1.0
    model = spec.compile()
    data = mujoco.MjData(model)

    if gripper == 'v22e4':
        for side in ARM_SIDES:
            for finger in ('left', 'right'):
                joint = model.joint(f'{side}/{finger}_finger')
                data.qpos[joint.qposadr[0]] = 0.037

            actuator = model.actuator(f'{side}/gripper')
            data.ctrl[actuator.id] = 0.037

    return model, data


def place_vial(model, data, xy):
    target = model.body('truck').mocapid[0]
    joint = model.joint('vial_joint')

    qpos_address = model.jnt_qposadr[joint.id]
    dof_address = model.jnt_dofadr[joint.id]

    data.mocap_pos[target, :2] = xy

    data.qpos[qpos_address:qpos_address + 7] = [xy[0], xy[1], 0.0216, 1.0, 0.0, 0.0, 0.0]

    data.qvel[dof_address:dof_address + 6] = 0.0

    mujoco.mj_forward(model, data)


class Arm:
    def __init__(self, model, side):
        self.model, self.side = model, side
        ids = [model.joint(f'{side}/{n}').id for n in JOINTS]
        self.qpos = np.array([model.jnt_qposadr[i] for i in ids])
        self.dof = np.array([model.jnt_dofadr[i] for i in ids])
        self.range = model.jnt_range[ids]
        self.ik_range = self.range + np.array([JOINT_MARGIN, -JOINT_MARGIN])
        self.act = np.array([model.actuator(f'{side}/{n}').id for n in JOINTS])
        self.base = model.body(f'{side}/base_link').id
        self.tip = model.body(f'{side}/gripper_link').id
        self.tcp_offset = model.site(f'{side}/grasp_tcp').pos.copy()
        self.grasp_closing_position = float(model.numeric(f'{side}/grasp_closing_position').data[0])
        self.ik_data = mujoco.MjData(model)

    def set(self, data, q):
        data.qpos[self.qpos] = q
        data.ctrl[self.act] = q

    def measured(self, data):
        return data.qpos[self.qpos].copy()

    def tip_in_base(self, data):
        rotation = data.xmat[self.base].reshape(3, 3)
        return rotation.T @ (data.xpos[self.tip]-data.xpos[self.base])

    def solve(self, position, seed, quat=GRASP, *, free_yaw=False, direction=DOWN):
        """Damped least-squares IK in the base frame. Kinematic only: no collision planning."""
        data = self.ik_data
        lower, upper = self.ik_range.T
        data.qpos[self.qpos] = np.clip(seed, lower, upper)
        goal, jp, jr = np.empty(4), np.empty((3, self.model.nv)), np.empty((3, self.model.nv))
        inverse, delta, re = np.empty(4), np.empty(4), np.empty(3)
        if free_yaw:
            reference = np.eye(3)[np.argmin(np.abs(direction))]
            tangent = np.cross(direction, reference)
            tangent /= np.linalg.norm(tangent)
            tilt_axes_local = np.stack((tangent, np.cross(direction, tangent)))
        damping = 1e-4 * np.eye(5 if free_yaw else 6)
        for _ in range(100):
            mujoco.mj_kinematics(self.model, data)
            mujoco.mj_comPos(self.model, data)
            rotation = data.xmat[self.base].reshape(3, 3)
            pe = data.xpos[self.base]+rotation @ np.asarray(position)-data.xpos[self.tip]
            if free_yaw:
                # Align the tool axis while leaving twist around that axis free.
                tool_axis = data.xmat[self.tip].reshape(3, 3)[:, 0]
                tilt_axes = tilt_axes_local @ rotation.T
                desired = rotation @ direction
                cross = np.cross(tool_axis, desired)
                sine = np.linalg.norm(cross)
                angle = np.arctan2(sine, tool_axis @ desired)
                rotation_error = tilt_axes @ (cross * (angle / max(sine, 1e-12)))
            else:
                mujoco.mju_mulQuat(goal, data.xquat[self.base], quat)
                mujoco.mju_negQuat(inverse, data.xquat[self.tip])
                mujoco.mju_mulQuat(delta, goal, inverse)
                mujoco.mju_quat2Vel(re, delta, 1.0)
                angle = np.linalg.norm(re)
                rotation_error = re
            if np.linalg.norm(pe) < 1e-4 and angle < 1e-3:
                return data.qpos[self.qpos].copy()
            mujoco.mj_jacBody(self.model, data, jp, jr, self.tip)
            angular_jac = jr[:, self.dof]
            if free_yaw:
                angular_jac = tilt_axes @ angular_jac
            jac = np.vstack((jp[:, self.dof], angular_jac))
            step = jac.T @ np.linalg.solve(jac @ jac.T + damping, np.r_[pe, rotation_error])
            step *= min(1.0, 0.2/max(np.max(np.abs(step)), 1e-9))
            data.qpos[self.qpos] = np.clip(data.qpos[self.qpos]+step, lower, upper)
        return None

    def gravity(self, q):
        """Static torque about each joint (N m) with the simulated gripper."""
        data = mujoco.MjData(self.model)
        data.qpos[self.qpos] = q
        mujoco.mj_forward(self.model, data)
        return data.qfrc_bias[self.dof].copy()


def to_arm(side, x, y):
    """Left-base XY to the selected arm's base frame, as in target_once.py."""
    return (x, y) if side == 'left' else (BASE_SEPARATION-x, -y)


def start(model, data, pose=READY):
    arms = {s: Arm(model, s) for s in ARM_SIDES}
    for arm in arms.values():
        arm.set(data, pose)
    mujoco.mj_forward(model, data)
    return arms


def move(model, data, arm, goal, speed=0.5, settle=3.0, callback=None):
    """Joint-space ramp at `speed` rad/s, then settle. Returns the final joint error."""
    begin = data.ctrl[arm.act].copy()
    goal = np.asarray(goal)
    duration = max(np.max(np.abs(goal-begin))/speed, model.opt.timestep)
    started = data.time
    while data.time-started < (duration + settle):
        data.ctrl[arm.act] = (begin + (goal-begin)*min(1.0, (data.time-started)/duration))
        mujoco.mj_step(model, data)
        if callback:
            callback()
    return arm.measured(data)-goal


def move_to_ready(model, data, arms, viewer=None, demo_speed=1):
    """Unfold the selected arms together and wait for their measured READY pose."""
    goal = np.asarray(READY)
    begins = {side: data.ctrl[arm.act].copy() for side, arm in arms.items()}
    # A smooth joint ramp keeps the speed below 0.75 rad/s and starts at rest.
    duration = max(
        1.5 * max(np.max(np.abs(goal - begin)) for begin in begins.values()) / 0.75,
        model.opt.timestep,
    )
    started = data.time
    deadline = started + duration + 5.0
    steps_per_frame = 8 * demo_speed
    logger.info('Moving from REST to READY')
    while data.time < deadline:
        if viewer is not None and not viewer.is_running():
            return False
        frame_started = time.monotonic()
        for _ in range(steps_per_frame):
            t = min(1.0, (data.time - started) / duration)
            progress = t * t * (3.0 - 2.0 * t)
            for side, arm in arms.items():
                data.ctrl[arm.act] = begins[side] + (goal - begins[side]) * progress
            mujoco.mj_step(model, data)
        if viewer is not None:
            viewer.sync()
            time.sleep(max(0.0, 8 * model.opt.timestep - (time.monotonic() - frame_started)))
        if data.time >= started + duration and all(
            np.max(np.abs(arm.measured(data) - goal)) <= PARK_POSITION_TOL
            and np.max(np.abs(data.qvel[arm.dof])) <= PARK_VELOCITY_TOL
            for arm in arms.values()
        ):
            for arm in arms.values():
                data.ctrl[arm.act] = goal
            logger.info('READY reached')
            return True
    logger.error('Startup timed out before the arms reached READY')
    return False

def outside_workspace(target_xy, handoff=False):
    x, y = target_xy
    if not REACH_MIN <= math.hypot(x, y) <= REACH_MAX:
        return 'outside the radial workspace'
    if handoff:
        if math.dist(target_xy, HANDOFF_XY) > HANDOFF_RADIUS:
            return 'outside the handoff area'
    elif x > MAX_FORWARD_X + 1e-12:
        return 'past the 0.450 m forward cutoff'
    return None


def drop_route(carrying_side, world_xy, *, coordinated):
    """Return the sequence of (arm, world XY) placements for a hand target."""
    if outside_workspace(to_arm(carrying_side, *world_xy)) is None:
        return [(carrying_side, tuple(world_xy))]

    if coordinated:
        other = 'right' if carrying_side == 'left' else 'left'
        if outside_workspace(to_arm(other, *world_xy)) is None:
            return [(carrying_side, HANDOFF_XY), (other, tuple(world_xy))]

    return []

def plan_hover(arm, command, target_xy, *, ready=False):
    """Sample a level Cartesian traverse followed by a vertical approach."""
    joints = [command]
    if not ready and np.allclose(command[1:], READY[1:]):
        # Aim the folded arm toward the truck before extending. With the waist
        # pre-aligned, the initial sideways IK step avoids the wrist singularity.
        aligned = command.copy()
        aligned[0] = np.clip(math.atan2(target_xy[1], target_xy[0]), *arm.ik_range[0])
        if abs(aligned[0] - command[0]) > 1e-6:
            joints.append(aligned)
    data = arm.ik_data
    data.qpos[arm.qpos] = joints[-1]
    mujoco.mj_kinematics(arm.model, data)
    start = arm.tip_in_base(data)
    rotation = data.xmat[arm.base].reshape(3, 3)
    start_axis = rotation.T @ data.xmat[arm.tip].reshape(3, 3)[:, 0]
    hover = TARGET_Z + HOVER_MARGIN
    if ready:
        folded = np.array(READY)
        folded[0] = np.clip(math.atan2(start[1], start[0]), *arm.ik_range[0])
        data.qpos[arm.qpos] = folded
        mujoco.mj_kinematics(arm.model, data)
        finish = arm.tip_in_base(data)
        end_axis = rotation.T @ data.xmat[arm.tip].reshape(3, 3)[:, 0]
    else:
        finish = np.array([*target_xy, hover])
        end_axis = DOWN
    travel_z = max(start[2], finish[2])
    lifted = np.array([*start[:2], travel_z])
    above = np.array([*finish[:2], travel_z])
    for begin, end, axis_from, axis_to in (
        (start, lifted, start_axis, start_axis),
        (lifted, above, start_axis, end_axis),
        (above, finish, end_axis, end_axis),
    ):
        if np.allclose(begin, end) and np.allclose(axis_from, axis_to):
            continue
        intervals = max(1, math.ceil(np.linalg.norm(end - begin) / WAYPOINT_SPACING),
                        math.ceil(np.linalg.norm(axis_to - axis_from) / 0.08))
        for t in np.linspace(0.0, 1.0, intervals + 1)[1:]:
            direction = (1 - t) * axis_from + t * axis_to
            direction /= np.linalg.norm(direction)
            q = arm.solve(begin + t * (end - begin), joints[-1],
                          free_yaw=True, direction=direction)
            if q is None:
                return None
            if np.max(np.abs(q - joints[-1])) > 1e-6:
                joints.append(q)
    if ready:
        # Fold along the current radial direction before centering the waist.
        for pose in (folded, np.asarray(READY)):
            if np.max(np.abs(joints[-1] - pose)) > 1e-6:
                joints.append(pose)
    return np.array(joints)


class HoverTracker:
    def __init__(self, model, data, arm):
        self.model, self.data, self.arm = model, data, arm
        self.last_target = None
        self.path = None
        self.status = None
        self.speed = 0.0
        self.distance = 0.0

    def hold(self):
        self.last_target = None
        self.path = None
        self.speed = 0.0

    def set_path(self, path):
        self.path = path
        self.distance = 0.0
        if path is None:
            self.speed = 0.0
        else:
            lengths = np.abs(np.diff(path, axis=0)).max(axis=1)
            self.distances = np.r_[0.0, np.cumsum(lengths)]

    def update(self, target):
        blocked = outside_workspace(target)
        if blocked:
            self.hold()
        elif self.last_target is None or np.linalg.norm(target - self.last_target) >= TRACK_DEADBAND:
            command = self.data.ctrl[self.arm.act]
            self.set_path(plan_hover(self.arm, command, target))
            self.last_target = target
        status = blocked or ('no height-constrained IK path' if self.path is None else 'tracking')
        if status != self.status:
            logger.info('%s arm: %s at local XY (%.4f, %.4f)', self.arm.side, status, *target)
            self.status = status

    def step(self):
        if self.path is not None:
            dt = self.model.opt.timestep
            remaining = self.distances[-1] - self.distance
            wanted = min(MAX_VEL, math.sqrt(2 * MAX_ACC * remaining))
            self.speed += np.clip(wanted - self.speed, -MAX_ACC * dt, MAX_ACC * dt)
            self.distance = min(self.distance + self.speed * dt, self.distances[-1])
            self.data.ctrl[self.arm.act] = [
                np.interp(self.distance, self.distances, joint) for joint in self.path.T
            ]
        mujoco.mj_step(self.model, self.data)


class CoordinatedTracker:
    """Keep the current arm until it loses the target, then try the other arm."""
    def __init__(self, model, data, arms):
        self.model, self.data = model, data
        self.trackers = {side: HoverTracker(model, data, arms[side]) for side in ARM_SIDES}
        self.active = None
        self.extended = None
        self.parking = False
        self.traveled = []
        self.failed_resume = None
        self.reachable_since = {}
        self.park_settle_since = None
        self.status = None

    def report(self, status, world_xy):
        if status != self.status:
            logger.info('coord: %s at world XY (%.4f, %.4f)', status, *world_xy)
            self.status = status

    def start_parking(self, world_xy):
        outgoing = self.trackers[self.extended]
        command = self.data.ctrl[outgoing.arm.act]
        return_path = plan_hover(outgoing.arm, command, None, ready=True)
        if return_path is None:
            # Retrace commands already executed from READY when fresh IK fails.
            return_path = np.asarray([command, *reversed(self.traveled)])
            distinct = np.r_[True, np.any(np.diff(return_path, axis=0) != 0, axis=1)]
            return_path = return_path[distinct]
        outgoing.set_path(return_path)
        self.parking = True
        self.park_settle_since = None
        self.failed_resume = None
        self.report(f'{self.extended} arm returning to READY', world_xy)

    def update(self, world_xy):
        targets = {side: np.asarray(to_arm(side, *world_xy)) for side in ARM_SIDES}
        eligible = set()
        for side, target in targets.items():
            if outside_workspace(target) is not None:
                self.reachable_since.pop(side, None)
            else:
                since = self.reachable_since.setdefault(side, self.data.time)
                if self.data.time - since >= COORD_REACH_DWELL:
                    eligible.add(side)

        if self.parking:
            outgoing = self.trackers[self.extended]
            target = targets[self.extended]
            if self.extended not in self.reachable_since:
                self.failed_resume = None
            elif self.extended in eligible:
                failed = self.failed_resume
                # Retry after meaningful motion of either the truck or the folding arm.
                if (failed is None or np.linalg.norm(target - failed[0]) >= TRACK_DEADBAND
                        or outgoing.distance - failed[1] >= 0.05):
                    command = self.data.ctrl[outgoing.arm.act]
                    path = plan_hover(outgoing.arm, command, target)
                    if path is not None:
                        outgoing.speed = 0.0
                        outgoing.set_path(path)
                        outgoing.last_target = target
                        self.active = self.extended
                        self.parking = False
                        self.failed_resume = None
                        self.report(f'{self.active} arm resumed tracking', world_xy)
                        return
                    self.failed_resume = (target, outgoing.distance)
            if outgoing.distance < outgoing.distances[-1]:
                return
            position_error = np.max(np.abs(outgoing.arm.measured(self.data) - READY))
            speed = np.max(np.abs(self.data.qvel[outgoing.arm.dof]))
            if position_error > PARK_POSITION_TOL or speed > PARK_VELOCITY_TOL:
                if self.park_settle_since is None:
                    self.park_settle_since = self.data.time
                if self.data.time - self.park_settle_since >= PARK_SETTLE_NOTICE:
                    self.report(f'waiting for {self.extended} arm to settle at READY', world_xy)
                return
            outgoing.hold()
            self.failed_resume = None
            self.extended = None
            self.traveled.clear()
            self.parking = False

        preferred = self.extended or 'left'
        other = 'right' if preferred == 'left' else 'left'
        self.active = None
        for side in (preferred, other):
            tracker = self.trackers[side]
            if side not in eligible:
                tracker.hold()
                continue
            tracker.update(targets[side])
            if tracker.path is None:
                continue
            if self.extended is not None and side != self.extended:
                tracker.hold()
                self.start_parking(world_xy)
                return
            if self.extended is None:
                self.traveled.append(self.data.ctrl[tracker.arm.act])
            self.active = self.extended = side
            self.report(f'{side} arm tracking', world_xy)
            return
        if self.extended in eligible:
            outgoing = self.trackers[self.extended]
            command = self.data.ctrl[outgoing.arm.act]
            if not np.allclose(command, READY):
                self.start_parking(world_xy)
                return
        self.report('waiting for stable reach' if self.reachable_since and not eligible
                    else 'both arms holding', world_xy)

    def step(self):
        moving = self.extended if self.parking else self.active
        if moving is None:
            mujoco.mj_step(self.model, self.data)
        else:
            tracker = self.trackers[moving]
            tracker.step()
            command = self.data.ctrl[tracker.arm.act]
            if np.max(np.abs(command - self.traveled[-1])) >= 0.005:
                self.traveled.append(command)


def follow_position(model, data, tracker, viewer, ready_hold, target_xy):
    truck_pos = data.mocap_pos[model.body('truck').mocapid[0]]
    ready_until = data.time + ready_hold
    dt = model.opt.timestep
    while viewer.is_running():
        frame_started = time.monotonic()
        viewer.sync()
        if data.time >= ready_until:
            tracker.update(target_xy(truck_pos[:2]))
        for _ in range(8):
            tracker.step()
        time.sleep(max(0.0, 8 * dt - (time.monotonic() - frame_started)))


def follow_truck(model, data, arm, viewer, ready_hold=0.0):
    """Track the truck with a height-constrained path."""
    tracker = HoverTracker(model, data, arm)
    follow_position(model, data, tracker, viewer, ready_hold,
                    lambda xy: np.asarray(to_arm(arm.side, *xy)))


def follow_grasp(model, data, tracker, viewer, demo_speed=1):
    """Wait for a new placement, approach with the selected arm, then grasp."""
    from grasp_demo import GraspResult, run_grasp_cycle, vial_on_table
    from hand_target import StableHandTarget

    coordinated = isinstance(tracker, CoordinatedTracker)
    truck_pos = data.mocap_pos[model.body('truck').mocapid[0]]
    target = None
    frame_count = 0
    steps_per_frame = 8 * demo_speed
    dwell = StableHandTarget()

    def render_step():
        nonlocal frame_count
        if not viewer.is_running():
            raise SystemExit
        frame_count += 1
        if frame_count % steps_per_frame == 0:
            viewer.sync()
            time.sleep(8 * model.opt.timestep)

    viewer.set_status('Drag the vial to start a new pick')
    while viewer.is_running():
        viewer.sync()
        if viewer.take_grasp_request():
            target = truck_pos[:2].copy()
            sides = ARM_SIDES if coordinated else (tracker.arm.side,)
            if all(outside_workspace(to_arm(side, *target)) for side in sides):
                viewer.set_status('Outside reach - move the vial again')
                viewer.unlock_grasp()
                target = None
            else:
                viewer.set_status('Object locked - approaching')
                approach_started = data.time

        if target is None:
            # No automatic re-pick after a successful placement.
            for _ in range(steps_per_frame):
                mujoco.mj_step(model, data)
            time.sleep(8 * model.opt.timestep)
            continue

        if coordinated:
            tracker.update(target)
            active = tracker.trackers[tracker.active] if tracker.active else None
        else:
            tracker.update(np.asarray(to_arm(tracker.arm.side, *target)))
            active = tracker

        for _ in range(steps_per_frame):
            tracker.step()
        time.sleep(8 * model.opt.timestep)

        if data.time - approach_started > 25.0:
            viewer.set_status('Approach timed out - object locked, restart the sim')
            target = None
            continue

        if active is None or active.path is None:
            continue

        arm = active.arm
        position_error = np.max(np.abs(arm.measured(data) - data.ctrl[arm.act]))
        velocity = np.max(np.abs(data.qvel[arm.dof]))
        if (active.distance < active.distances[-1]
                or position_error >= 0.02 or velocity >= 0.08):
            continue

        dwell.reset()
        last_poll = -np.inf
        hand_shown = False
        last_route_length = None
        route = []

        def select_drop():
            nonlocal last_poll, hand_shown, last_route_length, route
            if not hand_shown:
                viewer.show_hand()
                if leg == 1:
                    viewer.set_status(f'No clear delivery path - move the hand within {arm.side} reach')
                elif coordinated:
                    viewer.set_status('Drag the hand to the final destination, then release')
                hand_shown = True
            # Use the same timestamp/XY contract as a future perception source.
            if data.time - last_poll < 0.03:
                return None
            last_poll = data.time
            observation = viewer.hand_observation()
            if observation is None:
                last_route_length = None
                return dwell.update(None)
            _, xy = observation
            candidate = drop_route(arm.side, xy, coordinated=coordinated and leg == 0)
            if len(candidate) != last_route_length:
                if not candidate:
                    viewer.set_status('Outside reach - move the hand')
                elif len(candidate) == 2:
                    viewer.set_status('Hold still for a tabletop handoff')
                else:
                    viewer.set_status('Hold still for direct delivery')
                last_route_length = len(candidate)

            confirmed = dwell.update(observation if candidate else None)
            if confirmed is None:
                return None
            route = candidate
            return route[0][1]

        def follow_path(controller, path):
            moving = controller.arm
            controller.set_path(path)
            deadline = data.time + 25.0
            while data.time < deadline:
                controller.step()
                render_step()
                if (controller.distance >= controller.distances[-1]
                        and np.max(np.abs(moving.measured(data) - path[-1])) < PARK_POSITION_TOL
                        and np.max(np.abs(data.qvel[moving.dof])) < PARK_VELOCITY_TOL):
                    controller.hold()
                    mujoco.mj_forward(model, data)
                    return True
            controller.hold()
            return False

        def confirm_destination(_):
            # The red marker always shows the user's final destination.
            viewer.confirm_hand_target(np.asarray(route[-1][1]))

        destination_sent = False

        def saved_destination():
            nonlocal destination_sent
            # A second request means the receiver rejected the saved drop.
            # Keep holding the vial while the user selects a new destination.
            if destination_sent:
                return select_drop()
            destination_sent = True
            return route[1][1]

        planned_return = None

        def save_return(path):
            nonlocal planned_return
            planned_return = path

        target = None
        vial = model.body('vial').id
        for leg in range(2):
            arm = active.arm
            planned_return = None
            try:
                result = run_grasp_cycle(
                    model, data, arm, select_drop if leg == 0 else saved_destination,
                    callback=render_step, status=viewer.set_status,
                    target_accepted=confirm_destination,
                    return_planned=save_return, handoff_drop=coordinated and leg == 0,
                )
            except RuntimeError as error:
                viewer.set_status(f'{error} - object locked, restart the sim')
                break

            active.hold()
            if result is GraspResult.FAULT or not vial_on_table(model, data):
                viewer.set_status('Cycle stopped - object remains locked; restart the sim')
                break

            # A failed pickup needs a return from its recovered hover pose.
            if planned_return is None:
                planned_return = plan_hover(arm, data.ctrl[arm.act], None, ready=True)
            viewer.set_status(f'{arm.side} returning to READY')
            if planned_return is None or not follow_path(active, planned_return):
                viewer.set_status('Return to READY failed - object remains locked')
                break

            if coordinated:
                tracker.active = tracker.extended = None
                tracker.traveled.clear()
                tracker.reachable_since.clear()

            if result is GraspResult.RETRY or leg == 1 or len(route) == 1:
                viewer.clear_hand()
                viewer.unlock_grasp()
                viewer.set_status('Placement complete - drag the vial again'
                                  if result is GraspResult.PLACED else 'Pickup failed - move the vial')
                break

            # Only start the receiver once the first arm has parked. Use the
            # measured vial position to account for placement error.
            side = route[1][0]
            pickup = to_arm(side, *data.xpos[vial, :2])
            if (not vial_on_table(model, data) or data.xmat[vial, 8] < 0.99
                    or outside_workspace(pickup, handoff=True) is not None):
                viewer.set_status('Handoff check failed - object locked, restart the sim')
                break

            active = tracker.trackers[side]
            receiver = active.arm
            approach = plan_hover(receiver, data.ctrl[receiver.act], pickup)
            viewer.set_status(f'{side} arm approaching the handoff')
            if approach is None or not follow_path(active, approach):
                viewer.set_status('Handoff approach failed - object locked, restart the sim')
                break
            hand_shown = False
            dwell.reset()


def cursor_on_plane(scene, x, y, aspect, height):
    """Intersect the normalized cursor ray with a horizontal plane."""
    camera = mujoco.mjv_averageCamera(scene.camera[0], scene.camera[1])
    forward, up = camera.forward, camera.up
    right = np.cross(forward, up)
    span = camera.frustum_top - camera.frustum_bottom
    offset = (camera.frustum_center + (x - 0.5) * aspect * span) * right
    offset += (camera.frustum_bottom + y * span) * up
    origin = camera.pos
    if camera.orthographic:
        origin = origin + offset
        ray = forward
    else:
        ray = camera.frustum_near * forward + offset
    return origin[:2] + ((height - origin[2]) / ray[2]) * ray[:2]


@contextmanager
def drag_viewer(model, data, grasp_mode=False):
    import glfw

    if not glfw.init():
        raise SystemExit('Could not open a display for the MuJoCo viewer.')
    try:
        window = glfw.create_window(1100, 750, 'ALOHA | Drag vial · Arrows orbit · +/- zoom · M measure', None, None)
        if not window:
            raise SystemExit('Could not create the MuJoCo viewer window.')
        glfw.make_context_current(window)
        scene = mujoco.MjvScene(model, maxgeom=2000)
        context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)
        camera, options = mujoco.MjvCamera(), mujoco.MjvOption()
        camera.lookat[:] = [BASE_SEPARATION / 2, 0, 0.20]
        camera.distance, camera.azimuth, camera.elevation = 1.8, 90, -55
        vial = model.body('vial')
        grab_height = None
        grab_offset = None
        locked = False
        pending = False
        moved = False
        measuring = False
        measurement_points = []
        hand = VirtualHand(model, data)
        options.geomgroup[HAND_GEOM_GROUP] = 0
        category = mujoco.mjtCatBit.mjCAT_ALL

        def cursor(x, y):
            width, height = glfw.get_window_size(window)
            fw, fh = glfw.get_framebuffer_size(window)
            return x / max(width, 1), 1 - y / max(height, 1), fw / max(fh, 1)

        def on_button(window, button, action, mods):
            nonlocal grab_height, grab_offset, locked, pending, moved
            if button != glfw.MOUSE_BUTTON_LEFT:
                return

            if measuring:
                if action == glfw.PRESS:
                    x, y, aspect = cursor(*glfw.get_cursor_pos(window))
                    point = np.empty(3)
                    ids = [np.empty(1, dtype=np.int32) for _ in range(3)]
                    body = mujoco.mjv_select(model, data, options, aspect, x, y, scene, point, *ids)
                    if body >= 0:
                        if len(measurement_points) == 2:
                            measurement_points.clear()
                        # Store points in their body's frame so they follow moving parts.
                        rotation = data.xmat[body].reshape(3, 3)
                        local_point = rotation.T @ (point - data.xpos[body])
                        measurement_points.append((body, local_point))
                return

            if action == glfw.RELEASE:
                hand.release()
                if not locked and grasp_mode and moved:
                    locked = True
                    pending = True
                moved = False
                grab_height = None
                return

            if action == glfw.PRESS:
                grab_height = None
                if locked and not hand.visible:
                    return
                x, y, aspect = cursor(*glfw.get_cursor_pos(window))
                point = np.empty(3)
                ids = [np.empty(1, dtype=np.int32) for _ in range(3)]
                body = mujoco.mjv_select(model, data, options, aspect, x, y, scene, point, *ids)
                if locked and hand.visible and body == hand.body_id:
                    hand.grab()
                    grab_height = point[2]
                    grab_offset = hand.position[:2] - point[:2]
                elif not locked and body == vial.id:
                    grab_height = point[2]
                    grab_offset = data.xpos[vial.id, :2] - point[:2]

        def on_motion(window, x, y):
            nonlocal moved
            if grab_height is None:
                return
            xy = cursor_on_plane(scene, *cursor(x, y), grab_height) + grab_offset
            if hand.dragging:
                hand.move(xy)
            elif not locked:
                if np.isfinite(xy).all():
                    place_vial(model, data, xy)
                    moved = True

        def zoom(steps):
            if grab_height is not None or steps == 0:
                return
            distance = np.clip(camera.distance * 0.85 ** steps, 0.08, 5.0)
            scale = distance / camera.distance
            # Zoom towards the visible surface under the cursor.
            x, y, aspect = cursor(*glfw.get_cursor_pos(window))
            point = np.empty(3)
            ids = [np.empty(1, dtype=np.int32) for _ in range(3)]
            body = mujoco.mjv_select(model, data, options, aspect, x, y, scene, point, *ids)
            if body >= 0:
                camera.lookat[:] += (point - camera.lookat) * (1.0 - scale)
            camera.distance = distance

        def on_scroll(window, x_offset, y_offset):
            zoom(y_offset)

        def on_key(window, key, scancode, action, mods):
            nonlocal measuring
            if action not in (glfw.PRESS, glfw.REPEAT):
                return

            if key == glfw.KEY_M and action == glfw.PRESS:
                if grab_height is None:
                    measuring = not measuring
                    measurement_points.clear()
                return

            gripper_keys = {
                glfw.KEY_1: ('left', True),
                glfw.KEY_2: ('left', False),
                glfw.KEY_3: ('right', True),
                glfw.KEY_4: ('right', False),
            }

            if key in gripper_keys and action == glfw.PRESS and not locked:
                side, open_gripper = gripper_keys[key]
                actuator = model.actuator(f'{side}/gripper')
                closed_pos, open_pos = actuator.ctrlrange
                data.ctrl[actuator.id] = open_pos if open_gripper else closed_pos

            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(window, True)
            if grab_height is None:
                if key in (glfw.KEY_EQUAL, glfw.KEY_KP_ADD):
                    zoom(1.0)
                elif key in (glfw.KEY_MINUS, glfw.KEY_KP_SUBTRACT):
                    zoom(-1.0)
                elif key == glfw.KEY_HOME:
                    camera.lookat[:] = [BASE_SEPARATION / 2, 0, 0.20]
                    camera.distance, camera.azimuth, camera.elevation = 1.8, 90, -55
                camera.azimuth += 5 * ((key == glfw.KEY_RIGHT) - (key == glfw.KEY_LEFT))
                tilt = 5 * ((key == glfw.KEY_UP) - (key == glfw.KEY_DOWN))
                camera.elevation = np.clip(camera.elevation + tilt, -89, -25)

        glfw.set_mouse_button_callback(window, on_button)
        glfw.set_cursor_pos_callback(window, on_motion)
        glfw.set_scroll_callback(window, on_scroll)
        glfw.set_key_callback(window, on_key)

        class Viewer:
            def lock_grasp(self):
                nonlocal locked
                locked = True

            def take_grasp_request(self):
                nonlocal pending
                requested = pending
                pending = False
                return requested

            def unlock_grasp(self):
                nonlocal locked
                locked = False

            def set_status(self, message):
                glfw.set_window_title(window, f'ALOHA | {message}')

            def show_hand(self):
                hand.show()
                self.set_status('Drag the hand into the carrying arm’s reach, then release')

            def hand_observation(self):
                return hand.observation()

            def confirm_hand_target(self, xy):
                hand.confirm(xy)

            def clear_hand(self):
                hand.clear()

            def is_running(self):
                return not glfw.window_should_close(window)

            def sync(self):
                options.geomgroup[HAND_GEOM_GROUP] = int(hand.visible)
                mujoco.mjv_updateScene(model, data, options, None, camera, category, scene)
                if hand.marker is not None and scene.ngeom < scene.maxgeom:
                    # Keep the selected palm center visible after hiding the hand.
                    color = [0.95, 0.05, 0.05, 1.0]
                    table = model.geom('table')
                    top = data.geom_xpos[table.id, 2] + table.size[2]
                    mujoco.mjv_initGeom(
                        scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                        np.full(3, 0.012), np.array([*hand.marker, top + 0.012]),
                        np.eye(3).ravel(), np.array(color, dtype=np.float32)
                    )
                    scene.ngeom += 1
                if measuring:
                    # Convert the selected points back to world coordinates each frame.
                    points = [
                        data.xpos[body] + data.xmat[body].reshape(3, 3) @ local_point
                        for body, local_point in measurement_points
                    ]
                    color = np.array([1.0, 0.85, 0.0, 1.0], dtype=np.float32)
                    for point in points:
                        if scene.ngeom >= scene.maxgeom:
                            break
                        mujoco.mjv_initGeom(
                            scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                            np.full(3, 0.003), point, np.eye(3).ravel(), color
                        )
                        scene.ngeom += 1
                    if len(points) == 2 and scene.ngeom < scene.maxgeom:
                        if np.linalg.norm(points[1] - points[0]) > 1e-9:
                            geom = scene.geoms[scene.ngeom]
                            mujoco.mjv_initGeom(
                                geom, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3),
                                np.zeros(3), np.eye(3).ravel(), color
                            )
                            mujoco.mjv_connector(
                                geom, mujoco.mjtGeom.mjGEOM_LINE, 3.0, points[0], points[1]
                            )
                            scene.ngeom += 1
                viewport = mujoco.MjrRect(0, 0, *glfw.get_framebuffer_size(window))
                if viewport.width and viewport.height:
                    mujoco.mjr_render(viewport, scene, context)
                    if measuring:
                        if len(points) < 2:
                            labels = 'Measurement mode\nSelect a point on the model'
                            values = f'M to exit\nPoint {len(points) + 1} of 2'
                        else:
                            delta = (points[1] - points[0]) * 1000.0
                            labels = 'Distance\nDelta X\nDelta Y\nDelta Z\nMeasurement mode'
                            values = (
                                f'{np.linalg.norm(delta):.2f} mm\n'
                                f'{delta[0]:+.2f} mm\n{delta[1]:+.2f} mm\n'
                                f'{delta[2]:+.2f} mm\nClick to measure again | M to exit'
                            )
                        mujoco.mjr_overlay(
                            mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                            viewport, labels, values, context
                        )
                    glfw.swap_buffers(window)
                glfw.poll_events()

        try:
            yield Viewer()
        finally:
            context.free()
    finally:
        glfw.terminate()


def main():
    logging.basicConfig(level=logging.INFO, format='[%(levelname)s] %(message)s')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', choices=(*ARM_SIDES, 'coord'), default='left')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--native-viewer', action='store_true', help='open the standard MuJoCo UI')
    parser.add_argument('--grasp', action='store_true', help='Enable automatic grasp-and-place cycles')
    parser.add_argument('--demo-speed', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--gripper', choices=('menagerie', 'v22e4'), default='menagerie')
    args = parser.parse_args()
    if args.grasp and (args.headless or args.native_viewer):
        parser.error('--grasp requires the interactive drag viewer; use grasp_demo.py for headless testing.')
    model, data = build(tracking_side=args.arm, gripper=args.gripper)
    arms = start(model, data)
    coordinated = args.arm == 'coord'
    initial_side = 'left' if coordinated else args.arm
    arm = arms[initial_side]
    moving_arms = arms if coordinated else {initial_side: arm}
    for moving_arm in moving_arms.values():
        moving_arm.set(data, REST)

    initial_xy = (BASE_SEPARATION / 2, 0.0) if args.grasp else to_arm(
        initial_side, MAX_FORWARD_X, 0.0)
    place_vial(model, data, initial_xy)

    if args.headless and not move_to_ready(model, data, moving_arms):
        raise SystemExit('Startup failed: arms did not reach READY.')

    if coordinated:
        tracker = CoordinatedTracker(model, data, arms)
        if args.headless:
            for xy in ((0.45, 0.10), (BASE_SEPARATION / 2, 0.0),
                       (BASE_SEPARATION - 0.45, -0.10), (0.40, 0.10)):
                place_vial(model, data, xy)
                deadline = data.time + 18.0
                while data.time < deadline:
                    tracker.update(xy)
                    for _ in range(8):
                        tracker.step()
                if tracker.active is None:
                    print(f'truck {xy}: {tracker.status}')
                else:
                    tip = np.round(arms[tracker.active].tip_in_base(data), 3)
                    print(f'truck {xy}: {tracker.status}, local tip {tip}')
            return

    if args.headless:
        tracker = HoverTracker(model, data, arm)
        for local_xy in ((0.45, 0.0), (0.40, 0.20), (0.4505, 0.0), (0.45, 0.0)):
            x, y = to_arm(args.arm, *local_xy)
            place_vial(model, data, (x, y))
            tracker.update(np.asarray(local_xy))
            min_height = arm.tip_in_base(data)[2]
            if tracker.path is not None:
                deadline = data.time + tracker.distances[-1] / MAX_VEL + 3.0
                while data.time < deadline:
                    tracker.step()
                    min_height = min(min_height, arm.tip_in_base(data)[2])
            tip = np.round(arm.tip_in_base(data), 3)
            print(f'truck ({x:.4f}, {y:.4f}): {tracker.status}, tip {tip}, min Z {min_height:.4f} m')
        return

    if args.native_viewer:
        from mujoco import viewer
        window_context = viewer.launch_passive(model, data)
    else:
        window_context = drag_viewer(model, data, args.grasp)

    with window_context as window:
        if not args.native_viewer:
            window.lock_grasp()
            window.set_status('Moving from REST to READY')
        if not move_to_ready(model, data, moving_arms, window, args.demo_speed):
            return
        if not args.native_viewer:
            window.unlock_grasp()
            window.set_status('READY | Drag vial · Arrows orbit · +/- zoom · M measure')

        if args.grasp:
            if not coordinated:
                tracker = HoverTracker(model, data, arm)
            follow_grasp(model, data, tracker, window, args.demo_speed)

        elif coordinated:
            follow_position(model, data, tracker, window, READY_HOLD, np.asarray)

        else:
            follow_truck(model, data, arm, window, ready_hold=READY_HOLD)


if __name__ == '__main__':
    main()
