"""Check the simulated arm against this repo's joint limits, frames and target mapping."""
import math
import mujoco
import numpy as np
import pytest
from aloha_sim import Arm, BASE_SEPARATION, REST, TARGET_Z, build, move, start, to_arm

# aloha_vx300s.urdf.xacro expanded: lower, upper
LIMITS = [(-math.pi, math.pi), (-1.850049, 1.256637), (-1.762783, 1.605703),
          (-math.pi, math.pi), (-1.867502, 2.234021), (-math.pi, math.pi)]
# gripper_link in base_link, from the repo's own UrdfModel: q -> xyz
FK = [((0, 0, 0, 0, 0, 0), (0.429294, 0.0, 0.42705)),
      ((0.3, -0.96, 1.16, 0.2, -0.3, 0.1), (0.1461629, 0.0409273, 0.2948482)),
      ((-0.33, 0.176, -0.035, 0, 1.43, -0.337), (0.3861428, -0.1322635, 0.3000848)),
      ((0, -1.85, 1.6, 0, -1.85, 0), (-0.0493302, 0.0, 0.2360417))]


@pytest.fixture
def sim():
    model, data = build()
    return model, data, start(model, data)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_limits_and_fk_match_repo_urdf(sim, side):
    model, data, arms = sim
    np.testing.assert_allclose(arms[side].range, LIMITS, atol=1e-4)
    for q, xyz in FK:
        arms[side].set(data, q)
        mujoco.mj_kinematics(model, data)
        np.testing.assert_allclose(arms[side].tip_in_base(data), xyz, atol=1e-5)


def test_both_arms_map_one_truck_to_one_place(sim):
    model, data, arms = sim
    points = []
    for side, arm in arms.items():
        local = np.array((*to_arm(side, .45, .1), TARGET_Z))
        points.append(data.xpos[arm.base]+data.xmat[arm.base].reshape(3, 3) @ local)
    np.testing.assert_allclose(points[0], points[1], atol=1e-9)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_reaches_truck_hover(sim, side):
    model, data, arms = sim
    arm = arms[side]
    goal = (*to_arm(side, .45, .05), TARGET_Z)
    q = arm.solve(goal, arm.measured(data))
    assert q is not None
    move(model, data, arm, q)
    # Position servos droop under gravity, as the real ones do; 4 cm bounds it.
    assert np.linalg.norm(arm.tip_in_base(data)-goal) < .04


def test_rest_pose_is_stable(sim):
    model, data, arms = sim
    error = move(model, data, arms['left'], REST, settle=3)
    assert np.isfinite(error).all() and np.max(np.abs(error)) < .15
