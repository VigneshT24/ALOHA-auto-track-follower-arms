import mujoco
import numpy as np

from aloha_sim import (HANDOFF_XY, PARK_POSITION_TOL, PARK_VELOCITY_TOL, READY, REST,
    HoverTracker, build, move_to_ready, outside_workspace, place_vial,
    plan_hover, start, to_arm)
from grasp_demo import GraspResult, run_grasp_cycle, vial_on_table


def follow(tracker, path):
    """Wait until the arm finishes the path and settles at the last waypoint."""
    arm, data = tracker.arm, tracker.data
    tracker.set_path(path)
    deadline = data.time + 25.0

    while data.time < deadline:
        tracker.step()
        if (tracker.distance >= tracker.distances[-1]
                and np.max(np.abs(arm.measured(data) - path[-1])) < PARK_POSITION_TOL
                and np.max(np.abs(data.qvel[arm.dof])) < PARK_VELOCITY_TOL):
            mujoco.mj_forward(tracker.model, data)
            return

    raise RuntimeError(f'{arm.side} arm timed out')


def transfer(first, second):
    """Run a complete tabletop transfer and return each arm's XY error in metres."""
    model, data = build('coord', 'v22e4')
    arms = start(model, data, pose=REST)
    place_vial(model, data, to_arm(first, 0.33, 0.0))

    if not move_to_ready(model, data, arms):
        raise RuntimeError('Startup failed')

    vial = model.body('vial').id
    destination = to_arm(second, 0.33, 0.10)
    errors = {}

    for side, goal in ((first, HANDOFF_XY), (second, destination)):
        arm = arms[side]
        tracker = HoverTracker(model, data, arm)

        # Read the actual vial position again after the first arm places it.
        pickup = to_arm(side, *data.xpos[vial, :2])
        blocked = outside_workspace(pickup, handoff=(side == second))
        if blocked:
            raise RuntimeError(f'{side} pickup rejected: {blocked}')

        approach = plan_hover(arm, data.ctrl[arm.act], pickup)
        if approach is None:
            raise RuntimeError(f'{side} approach failed')
        follow(tracker, approach)

        # stop if the planner rejects the scripted destination.
        targets = [goal]

        def target():
            if not targets:
                raise RuntimeError(f'{side} arm rejected the drop target')
            return targets.pop()

        paths = []
        result = run_grasp_cycle(model, data, arm, target, return_planned=paths.append, handoff_drop=(side == first))
        if result is not GraspResult.PLACED:
            raise RuntimeError(f'{side} grasp failed: {result.value}')

        # the other arm must wait until this arm is parked and the vial is stable.
        follow(tracker, paths[0])
        np.testing.assert_allclose(arm.measured(data), READY, atol=PARK_POSITION_TOL)
        if not vial_on_table(model, data) or data.xmat[vial, 8] < 0.99:
            raise RuntimeError('Vial is moving, tilted or off the table')

        error = np.linalg.norm(data.xpos[vial, :2] - goal)
        errors[side] = error
        print(f'{side} back at READY, placement error {error * 1000:.1f} mm')

    return errors


if __name__ == '__main__':
    transfer('left', 'right')
    transfer('right', 'left')
