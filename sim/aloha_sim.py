"""Offline MuJoCo simulation of the two follower arms. No ROS and no hardware access."""
import argparse
import math
import time
from pathlib import Path

import mujoco
import numpy as np

MODEL = Path(__file__).parent/'third_party/mujoco_menagerie/aloha/aloha.xml'
JOINTS = ('waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate')
BASE_SEPARATION = 0.9652   # target_once.py map_target()
TARGET_Z = 0.300           # absolute, in the arm base frame
REST = (0., -1.85, 1.60, 0., -1.85, 0.)   # folded rest, just inside the joint limits
READY = (0., -0.96, 1.16, 0., -0.3, 0.)   # Menagerie neutral pose
# Planner convention: rotation.y = 90 deg, then yaw by A-D.
GRASP = np.array([math.sqrt(.5), 0., math.sqrt(.5), 0.])   # w x y z


def build():
    if not MODEL.exists():
        raise SystemExit('Model not found. Run sim/setup.sh first.')
    spec = mujoco.MjSpec.from_file(str(MODEL))
    for side, x in (('left', 0.), ('right', BASE_SEPARATION)):
        spec.body(f'{side}/base_link').pos = [x, 0., .02]
    world = spec.worldbody
    world.add_light(pos=[.5, 0, 2.5], dir=[0, 0, -1])
    world.add_geom(name='table', type=mujoco.mjtGeom.mjGEOM_BOX, size=[.75, .5, .05],
                   pos=[BASE_SEPARATION/2, 0, -.0509], rgba=[.6, .5, .4, 1])
    truck = world.add_body(name='truck', mocap=True, pos=[.45, 0, .03])
    truck.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.06, .03, .03], rgba=[.8, .1, .1, 1],
                   contype=0, conaffinity=0)
    model = spec.compile()
    return model, mujoco.MjData(model)


class Arm:
    def __init__(self, model, side):
        self.model, self.side = model, side
        ids = [model.joint(f'{side}/{n}').id for n in JOINTS]
        self.qpos = np.array([model.jnt_qposadr[i] for i in ids])
        self.dof = np.array([model.jnt_dofadr[i] for i in ids])
        self.range = model.jnt_range[ids]
        self.act = np.array([model.actuator(f'{side}/{n}').id for n in JOINTS])
        self.base = model.body(f'{side}/base_link').id
        self.tip = model.body(f'{side}/gripper_link').id

    def set(self, data, q):
        data.qpos[self.qpos] = q
        data.ctrl[self.act] = q

    def measured(self, data):
        return data.qpos[self.qpos].copy()

    def tip_in_base(self, data):
        rotation = data.xmat[self.base].reshape(3, 3)
        return rotation.T @ (data.xpos[self.tip]-data.xpos[self.base])

    def solve(self, position, seed, quat=GRASP):
        """Damped least-squares IK in the base frame. Kinematic only: no collision planning."""
        data = mujoco.MjData(self.model)
        data.qpos[self.qpos] = seed
        goal, jp, jr = np.empty(4), np.empty((3, self.model.nv)), np.empty((3, self.model.nv))
        for _ in range(400):
            mujoco.mj_kinematics(self.model, data)
            mujoco.mj_comPos(self.model, data)
            rotation = data.xmat[self.base].reshape(3, 3)
            mujoco.mju_mulQuat(goal, data.xquat[self.base], quat)
            pe = data.xpos[self.base]+rotation @ np.asarray(position)-data.xpos[self.tip]
            inverse, delta, re = np.empty(4), np.empty(4), np.empty(3)
            mujoco.mju_negQuat(inverse, data.xquat[self.tip])
            mujoco.mju_mulQuat(delta, goal, inverse)
            mujoco.mju_quat2Vel(re, delta, 1.)
            if np.linalg.norm(pe) < 1e-4 and np.linalg.norm(re) < 1e-3:
                return data.qpos[self.qpos].copy()
            mujoco.mj_jacBody(self.model, data, jp, jr, self.tip)
            jac = np.vstack((jp[:, self.dof], jr[:, self.dof]))
            step = jac.T @ np.linalg.solve(jac @ jac.T+1e-4*np.eye(6), np.r_[pe, re])
            step *= min(1., .2/max(np.max(np.abs(step)), 1e-9))
            data.qpos[self.qpos] = np.clip(data.qpos[self.qpos]+step, self.range[:, 0], self.range[:, 1])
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
    arms = {s: Arm(model, s) for s in ('left', 'right')}
    for arm in arms.values():
        arm.set(data, pose)
    mujoco.mj_forward(model, data)
    return arms


def move(model, data, arm, goal, speed=.5, settle=3., callback=None):
    """Joint-space ramp at `speed` rad/s, then settle. Returns the final joint error."""
    begin = data.ctrl[arm.act].copy()
    goal = np.asarray(goal)
    duration = max(np.max(np.abs(goal-begin))/speed, model.opt.timestep)
    started = data.time
    while data.time-started < duration+settle:
        data.ctrl[arm.act] = begin+(goal-begin)*min(1., (data.time-started)/duration)
        mujoco.mj_step(model, data)
        if callback:
            callback()
    return arm.measured(data)-goal


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', choices=('left', 'right'), default='left')
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    model, data = build()
    arm = start(model, data)[args.arm]

    def run(callback=None, running=lambda: True):
        for x, y in ((.45, 0.), (.45, .10), (.50, -.10), (.45, 0.)):
            if not running():
                return
            data.mocap_pos[model.body('truck').mocapid[0]] = [x, y, .03]
            q = arm.solve((*to_arm(args.arm, x, y), TARGET_Z), arm.measured(data))
            if q is None:
                print(f'truck ({x:.2f}, {y:.2f}): no IK solution')
                continue
            error = move(model, data, arm, q, callback=callback)
            print(f'truck ({x:.2f}, {y:.2f}): tip', np.round(arm.tip_in_base(data), 3),
                  'shoulder error %.3f rad' % error[1])

    if args.headless:
        return run()
    import mujoco.viewer
    with mujoco.viewer.launch_passive(model, data) as viewer:
        clock = [time.monotonic()-data.time, 0]

        def sync():
            if not viewer.is_running():
                raise SystemExit
            clock[1] += 1
            if clock[1] % 8 == 0:
                viewer.sync()
                time.sleep(max(0., clock[0]+data.time-time.monotonic()))
        run(sync, viewer.is_running)
        while viewer.is_running():   # stay open; use the Control panel sliders
            mujoco.mj_step(model, data)
            sync()


if __name__ == '__main__':
    main()
