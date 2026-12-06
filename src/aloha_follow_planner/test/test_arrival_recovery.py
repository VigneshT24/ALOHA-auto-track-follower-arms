"""Behavioral regression tests for arrival recovery and invalid feedback."""
import json
import threading
from types import SimpleNamespace as S
from unittest.mock import Mock, patch
import pytest
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from aloha_follow_planner.arrival import ENCODER_STEP, within_joint_tolerance
from aloha_follow_planner.actuator_units import quantized_target
from aloha_follow_planner.planner import AlohaGraspPlanner as Planner, TargetRejected
from aloha_follow_planner.scoring import JOINTS
from test_execution import fake, Plant

pytestmark = pytest.mark.usefixtures('virtual_clock')


def test_recorded_23_count_boundary_is_consistent():
    assert within_joint_tolerance([23*ENCODER_STEP]*6, [0.]*6, .035)
    assert not within_joint_tolerance([24*ENCODER_STEP]*6, [0.]*6, .035)


@pytest.mark.parametrize('arm', ['left', 'right'])
def test_correction_reduces_constant_loaded_bias_and_preserves_original_goal(virtual_clock, arm):
    n = fake(arm, execute=True)
    n.execution_context = {}
    n.options.update(tracking_pause_error=.06)
    nominal = [0., .18, 0., 0., 0., 0.]
    original = quantized_target(nominal)[1]
    start = list(original); start[1] -= .03
    plant = Plant(n, virtual_clock, lag=.03, hold_error=True, start=start)
    n.endpoint_check = Mock(side_effect=lambda: abs(plant.q[1]-original[1]) < .01)
    assert n.correct_endpoint(nominal, nominal, 30.)
    assert abs(plant.q[1]-original[1]) < .01
    previous = nominal
    for _, q in plant.commands:
        assert max(abs(a-b) for a,b in zip(q,nominal)) <= .03000001
        assert max(abs(a-b) for a,b in zip(q,previous)) <= .00200001
        previous = q
    assert virtual_clock.now <= 8.
    assert n.check_path.call_count > 2


def test_correction_does_not_push_a_frozen_joint_repeatedly(virtual_clock):
    n = fake(execute=True); n.execution_context = {}
    nominal = [0.,.1,0.,0.,0.,0.]
    start = quantized_target(nominal)[1]; start[1] -= .025
    plant = Plant(n, virtual_clock, frozen=1, start=start)
    n.endpoint_check = Mock(return_value=False)
    assert not n.correct_endpoint(nominal, nominal, 30.)
    assert len(plant.commands) <= 21  # no second attempt without measured progress


@pytest.mark.parametrize('block', ['collision', 'bounds', 'motor_limit', 'fault', 'stop', 'rest'])
def test_correction_checks_before_any_publish(virtual_clock, block):
    n = fake(execute=True); n.execution_context = {}
    nominal = [.1]*6
    n.measured_positions.return_value = [.08]*6
    if block == 'collision': n.check_path.return_value = False
    if block == 'bounds': n.urdf.in_bounds.return_value = False
    if block == 'motor_limit': n.motor_limits = [(0,2048)]*6
    if block == 'fault': n.check_motor_health.side_effect = ValueError('motor fault')
    if block == 'stop': n.stop_event.set()
    if block == 'rest': n.returning_rest = True
    if block in ('fault', 'stop'):
        with pytest.raises(ValueError): n.correct_endpoint(nominal, nominal, 30.)
    else:
        assert not n.correct_endpoint(nominal, nominal, 30.)
    n.arm_pub.publish.assert_not_called()


def test_worsening_correction_stops_after_first_sample(virtual_clock):
    n = fake(execute=True); n.execution_context = {}
    nominal = [.1]*6
    plant = Plant(n, virtual_clock, start=[.08]*6)
    virtual_clock.callbacks.append(lambda dt: setattr(plant, 'q', [.05]*6))
    assert not n.correct_endpoint(nominal, nominal, 30.)
    assert len(plant.commands) == 1


def feedback_node(clock):
    n = fake(execute=True)
    n.execution_context = {}
    n.feedback_lock = threading.Lock(); n.feedback = None
    n.feedback_stats = dict(received=0, accepted=0, rejected=0, last_rejection=None, last_received=None)
    n.node.get_clock.return_value.now.side_effect = lambda: S(nanoseconds=int((100+clock.now)*1e9))
    return n


def message(clock, invalid=False):
    msg = JointState(name=list(JOINTS), position=[0.]*6)
    stamp = 100+clock.now
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int((stamp-int(stamp))*1e9)
    if invalid: msg.position[1] = float('nan')
    return msg


def test_invalid_read_cannot_reuse_preceding_valid_feedback(virtual_clock):
    n = feedback_node(virtual_clock)
    n.joint_callback(message(virtual_clock))
    n.joint_callback(message(virtual_clock, invalid=True))
    with pytest.raises(ValueError, match='invalid/stale'):
        Planner.measured_joints(n)
    n.arm_pub.publish.assert_not_called()
    assert .5 <= virtual_clock.now < .52


def test_brief_invalid_feedback_resumes_without_publishing(virtual_clock):
    n = feedback_node(virtual_clock)
    n.joint_callback(message(virtual_clock, invalid=True))
    virtual_clock.callbacks.append(lambda dt: n.joint_callback(message(virtual_clock)) if virtual_clock.now >= .05 else None)
    assert Planner.measured_joints(n) == dict.fromkeys(JOINTS, 0.)
    n.arm_pub.publish.assert_not_called()
    assert .05 <= virtual_clock.now < .1


def test_stationary_small_arrival_miss_is_recoverable_and_not_success(virtual_clock):
    n = fake(execute=True)
    n.options.update(waypoint_tolerance=.02, stall_error_threshold=.04,
                     tracking_pause_error=.05, stall_timeout=5.)
    Plant(n, virtual_clock, lag=.03, hold_error=True)
    n.select_path = Mock(return_value=[[0.]*6,[0.,.18,0.,0.,0.,0.]])
    n.display_path = Mock()
    n.execute_sequence(PoseStamped())
    assert n.follow_state == 'rejected'
    # Recoverable rejection is allowed to enter the checked rest workflow.
    with patch('aloha_follow_planner.planner.threading.Thread') as worker:
        response = n.request_rest(None, S(success=False, message=''))
        assert response.success
        worker.return_value.start.assert_called_once()


def test_failure_readback_includes_both_shadow_pairs():
    n = fake(); n.read_register = Mock(side_effect=lambda cmd,name,reg,count: [0]*count)
    result = Planner.log_command_readback(n,'tracking_stall',[0.]*6)
    assert set(result['shadows']) == {'shoulder_shadow','elbow_shadow'}
    assert 'Present_Current' in result['shadows']['shoulder_shadow']
    assert len(result['joint_error_deg']) == 6


def test_full_execution_corrects_endpoint_without_claiming_offset_arrival(virtual_clock):
    n = fake(execute=True)
    n.options.update(endpoint_correction=True, waypoint_tolerance=.035,
                     tracking_pause_error=.06, stall_error_threshold=.048, stall_timeout=5.)
    goal = [0.,.18,0.,0.,0.,0.]
    original = quantized_target(goal)[1]
    plant = Plant(n,virtual_clock,lag=.03,hold_error=True)
    n.endpoint_check = Mock(side_effect=lambda: abs(plant.q[1]-original[1]) < .01)
    n.execute_path([[0.]*6, goal], {})
    assert abs(plant.q[1]-original[1]) < .01
    assert plant.commands[-1][1][1] > goal[1]  # actual correction, not tolerance widening
    assert plant.commands[-1][1][1]-goal[1] <= .03


def test_invalid_feedback_pauses_real_stream_without_catchup_jump(virtual_clock):
    n = feedback_node(virtual_clock)
    plant = Plant(n,virtual_clock)
    n.measured_joints = Planner.measured_joints.__get__(n)
    n.measured_positions = Planner.measured_positions.__get__(n)
    outage = [None]
    def update_feedback(dt):
        if len(plant.commands) >= 3 and outage[0] is None:
            outage[0] = virtual_clock.now
        msg = message(virtual_clock)
        msg.position = list(plant.q)
        if outage[0] is not None and virtual_clock.now-outage[0] < .2:
            msg.position[0] = float('nan')
        n.joint_callback(msg)
    virtual_clock.callbacks.append(update_feedback)
    update_feedback(0.)
    n.execute_path([[0.]*6,[.08]*6], {})
    events = [json.loads(c.args[0][len('EXEC_DIAG '):])['event']
              for c in n.node.get_logger.return_value.info.call_args_list
              if c.args[0].startswith('EXEC_DIAG ')]
    assert 'FEEDBACK_PAUSED' in events and 'FEEDBACK_RESUMED' in events
    for (t,a),(u,b) in zip(plant.commands,plant.commands[1:]):
        assert max(abs(x-y) for x,y in zip(a,b)) <= .00600001
    assert any(u-t >= .2 for (t,_),(u,_) in zip(plant.commands,plant.commands[1:]))
