"""Regression checks for joint-close but Cartesian-inaccurate endpoints."""
import math
import numpy as np
import pytest
from unittest.mock import Mock
from aloha_follow_planner.endpoint_accuracy import position_error
from aloha_follow_planner.scoring import UrdfModel, JOINTS
from aloha_follow_planner.planner import AlohaGraspPlanner as Planner, TargetRejected
from test_selection import selector


def test_three_centimetre_tool_error_is_not_hidden_by_two_degree_joint_tolerance():
    xml = '''<robot name="lever"><link name="world"/><link name="base"/>
      <link name="arm"/><link name="tip"/>
      <joint name="mount" type="fixed"><parent link="world"/><child link="base"/>
        <origin xyz="2 3 0" rpy="0 0 1"/></joint>
      <joint name="shoulder" type="revolute"><parent link="base"/><child link="arm"/>
        <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
      <joint name="tool" type="fixed"><parent link="arm"/><child link="tip"/>
        <origin xyz="1 0 0"/></joint></robot>'''
    extra = ''.join(f'<link name="dummy_{name}"/><joint name="{name}" type="revolute">'
                    f'<parent link="tip"/><child link="dummy_{name}"/>'
                    '<limit lower="-3" upper="3" effort="1" velocity="1"/></joint>'
                    for name in JOINTS if name != 'shoulder')
    model = UrdfModel(xml.replace('</robot>', extra+'</robot>'))
    report = position_error(model, {'shoulder': .03}, 'tip', 'base', [1., 0., 0.])
    assert .03 < .035  # old joint-only acceptance would succeed
    assert report['error_m'] > .029
    assert report['tool_xyz_m'] == pytest.approx([math.cos(.03), math.sin(.03), 0.])
    exact = position_error(model, {'shoulder': 0.}, 'tip', 'base', [1., 0., 0.])
    assert exact['error_m'] < 1e-12  # base/world transform cancels correctly


def test_inaccurate_ik_is_rejected_before_any_planning():
    n, msg = selector()
    original = n.urdf.transforms
    def displaced(positions):
        frames, joints = original(positions)
        frames[n.tip][0, 3] += .05
        return frames, joints
    n.urdf.transforms = displaced
    with pytest.raises(TargetRejected, match='No feasible path'):
        n.select_path(msg, dict.fromkeys(n.urdf.limits, 0.))
    n.arm_planner.plan.assert_not_called()


def test_rest_never_uses_previous_tracking_target():
    n = Planner.__new__(Planner)
    n.returning_rest = True
    n.endpoint_target = [1., 2., 3.]
    n.measured_joints = Mock(side_effect=AssertionError('rest must not check a tracking target'))
    assert n.endpoint_check()


def test_joint_arrival_does_not_report_success_if_cartesian_check_fails(virtual_clock):
    from test_execution import fake, Plant
    n = fake(execute=True)
    n.endpoint_check = Mock(return_value=False)
    plant = Plant(n, virtual_clock)
    with pytest.raises(TargetRejected, match='target not reached'):
        n.execute_path([[0.]*6, [.05]*6], {})
    n.endpoint_check.assert_called()


def test_rest_endpoint_miss_is_not_recoverable_tracking_rejection(virtual_clock):
    from test_execution import fake, Plant
    n = fake(execute=True)
    n.returning_rest = True
    n.endpoint_check = Mock(return_value=False)
    plant = Plant(n, virtual_clock)
    with pytest.raises(ValueError, match='joint/Cartesian') as error:
        n.execute_path([[0.]*6, [.05]*6], {})
    assert not isinstance(error.value, TargetRejected)
