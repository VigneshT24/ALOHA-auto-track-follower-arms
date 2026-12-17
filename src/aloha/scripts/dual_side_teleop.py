#!/usr/bin/env python3

import argparse
import signal
from functools import partial

from aloha.constants import (
    DT,
    DT_DURATION,
    TELEOP_GRIPPER_JOINT_CLOSE_LEFT,
    TELEOP_GRIPPER_JOINT_CLOSE_RIGHT,
    teleop_gripper_command,
    LEADER_GRIPPER_CLOSE_THRESH,
    LEADER_GRIPPER_JOINT_MID,
    START_ARM_POSE,
)
from aloha.rest_motion import (
    FOLLOWER_REST_POSE,
    REST_MOVING_TIME,
    limit_violations,
    rest_waypoints,
)
from aloha.robot_utils import (
    enable_gravity_compensation,
    disable_gravity_compensation,
    get_arm_gripper_positions,
    move_arms,
    move_grippers,
    torque_off,
    torque_on,
)
from interbotix_common_modules.common_robot.robot import (
    create_interbotix_global_node,
    get_interbotix_global_node,
    robot_shutdown,
    robot_startup,
)
from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
from interbotix_xs_msgs.msg import JointSingleCommand
import rclpy


def opening_ceremony(
    leader_bot_left: InterbotixManipulatorXS,
    leader_bot_right: InterbotixManipulatorXS,
    follower_bot_left: InterbotixManipulatorXS,
    follower_bot_right: InterbotixManipulatorXS,
) -> None:
    """Move all 4 robots to a pose where it is easy to start demonstration."""
    # reboot gripper motors, and set operating modes for all motors
    follower_bot_left.core.robot_reboot_motors('single', 'gripper', True)
    follower_bot_left.core.robot_set_operating_modes('group', 'arm', 'position')
    follower_bot_left.core.robot_set_operating_modes('single', 'gripper', 'current_based_position')
    leader_bot_left.core.robot_set_operating_modes('group', 'arm', 'position')
    leader_bot_left.core.robot_set_operating_modes('single', 'gripper', 'position')
    follower_bot_left.core.robot_set_motor_registers('single', 'gripper', 'current_limit', 300)

    follower_bot_right.core.robot_reboot_motors('single', 'gripper', True)
    follower_bot_right.core.robot_set_operating_modes('group', 'arm', 'position')
    follower_bot_right.core.robot_set_operating_modes(
        'single', 'gripper', 'current_based_position'
    )
    leader_bot_right.core.robot_set_operating_modes('group', 'arm', 'position')
    leader_bot_right.core.robot_set_operating_modes('single', 'gripper', 'position')
    follower_bot_right.core.robot_set_motor_registers('single', 'gripper', 'current_limit', 300)

    torque_on(follower_bot_left)
    torque_on(leader_bot_left)
    torque_on(follower_bot_right)
    torque_on(leader_bot_right)

    # move arms to starting position
    start_arm_qpos = START_ARM_POSE[:6]
    move_arms(
        [leader_bot_left, follower_bot_left, leader_bot_right, follower_bot_right],
        [start_arm_qpos] * 4,
        moving_time=4.0,
    )
    # move grippers to starting position
    move_grippers(
        [leader_bot_left, follower_bot_left, leader_bot_right, follower_bot_right],
        [
            LEADER_GRIPPER_JOINT_MID, TELEOP_GRIPPER_JOINT_CLOSE_LEFT,
            LEADER_GRIPPER_JOINT_MID, TELEOP_GRIPPER_JOINT_CLOSE_RIGHT,
        ],
        moving_time=0.5
    )


def press_to_start(
    leader_bot_left: InterbotixManipulatorXS,
    leader_bot_right: InterbotixManipulatorXS,
    gravity_compensation: bool,
) -> None:
    # press gripper to start teleop
    # disable torque for only gripper joint of leader robot to allow user movement
    leader_bot_left.core.robot_torque_enable('single', 'gripper', False)
    leader_bot_right.core.robot_torque_enable('single', 'gripper', False)
    print('Close the grippers to start')
    pressed = False
    while rclpy.ok() and not pressed:
        pressed = (
            (get_arm_gripper_positions(leader_bot_left) < LEADER_GRIPPER_CLOSE_THRESH) and
            (get_arm_gripper_positions(leader_bot_right) < LEADER_GRIPPER_CLOSE_THRESH)
        )
        get_interbotix_global_node().get_clock().sleep_for(DT_DURATION)
    if gravity_compensation:
        enable_gravity_compensation(leader_bot_left)
        enable_gravity_compensation(leader_bot_right)
    else:
        torque_off(leader_bot_left)
        torque_off(leader_bot_right)
    print('Started!')


_lowering = False


def lower_followers_to_rest(follower_bots) -> None:
    """Slowly fold the followers to rest so they do not drop when teleop ends.

    Setpoints are streamed at the teleop rate along a minimum-jerk curve, so the
    motion does not depend on the driver's profile settings.
    Stop teleop (Ctrl+C) BEFORE stopping the bringup: the driver turns torque off when it exits.
    """
    global _lowering
    if _lowering:
        return
    _lowering = True
    print(f'Lowering followers to rest over {REST_MOVING_TIME:.0f} s; keep the bringup running until this finishes...')
    try:
        starts = [list(bot.core.joint_states.position[:6]) for bot in follower_bots]
        steps = max(1, int(REST_MOVING_TIME / DT))
        waypoints = [rest_waypoints(start, FOLLOWER_REST_POSE, steps) for start in starts]
        for step_targets in zip(*waypoints):
            for bot, target in zip(follower_bots, step_targets):
                bot.arm.set_joint_positions(target, blocking=False)
            get_interbotix_global_node().get_clock().sleep_for(DT_DURATION)
        print('Followers at rest. Safe to stop the bringup.')
    except Exception as exc:  # never raise out of a shutdown path
        print(f'Could not lower followers automatically ({exc}); support the arms before stopping the bringup.')


def preflight_limits(bots: dict) -> bool:
    """Refuse to start if any arm reads outside its motor position limits (e.g. a mis-fitted horn)."""
    ok = True
    for name, bot in bots.items():
        try:
            mins = bot.core.robot_get_motor_registers('group', 'arm', 'Min_Position_Limit')
            maxs = bot.core.robot_get_motor_registers('group', 'arm', 'Max_Position_Limit')
            positions = list(bot.core.joint_states.position[:6])
            if len(mins) != 6 or len(maxs) != 6 or len(positions) != 6:
                raise ValueError('unexpected register or joint state length')
        except Exception as exc:
            print(f'WARNING: could not check limits for {name} ({exc}); continuing without that check.')
            continue
        for joint, position, low, high in limit_violations(positions, mins, maxs):
            ok = False
            print(f'ERROR: {name} joint {joint + 1} reads {position:+.2f} rad, outside its limits '
                  f'[{low:+.2f}, {high:+.2f}]. Check the horn fit and servo configuration.')
    return ok


def signal_handler(sig, frame, leader_bot_left, leader_bot_right, follower_bots, gravity_compensation=False):
    print('You pressed Ctrl+C!')
    lower_followers_to_rest(follower_bots)
    if gravity_compensation:
        disable_gravity_compensation(leader_bot_left)
        disable_gravity_compensation(leader_bot_right)
    exit(1)


def main(args: dict) -> None:
    gravity_compensation = args.get('gravity_compensation', False)

    node = create_interbotix_global_node('aloha')
    follower_bot_left = InterbotixManipulatorXS(
        robot_model='vx300s',
        robot_name='follower_left',
        node=node,
        iterative_update_fk=False,
    )
    follower_bot_right = InterbotixManipulatorXS(
        robot_model='vx300s',
        robot_name='follower_right',
        node=node,
        iterative_update_fk=False,
    )
    leader_bot_left = InterbotixManipulatorXS(
        robot_model='wx250s',
        robot_name='leader_left',
        node=node,
        iterative_update_fk=False,
    )
    leader_bot_right = InterbotixManipulatorXS(
        robot_model='wx250s',
        robot_name='leader_right',
        node=node,
        iterative_update_fk=False,
    )

    _handler = partial(signal_handler, leader_bot_left=leader_bot_left, leader_bot_right=leader_bot_right, follower_bots=[follower_bot_left, follower_bot_right], gravity_compensation=gravity_compensation)
    signal.signal(signal.SIGINT, _handler)
    signal.signal(signal.SIGTERM, _handler)

    robot_startup(node)

    # Only touch the gravity compensation service when it was requested (-g);
    # without the interbotix_gravity_compensation node these calls wait forever.
    if gravity_compensation:
        disable_gravity_compensation(leader_bot_left)
        disable_gravity_compensation(leader_bot_right)

    all_bots = {
        'follower_left': follower_bot_left,
        'follower_right': follower_bot_right,
        'leader_left': leader_bot_left,
        'leader_right': leader_bot_right,
    }
    if not preflight_limits(all_bots):
        print('Not starting: no arm was moved. Fix the arm above, then run teleop again.')
        robot_shutdown(node)
        return

    opening_ceremony(
        leader_bot_left,
        leader_bot_right,
        follower_bot_left,
        follower_bot_right,
    )

    press_to_start(leader_bot_left, leader_bot_right, gravity_compensation)

    # Teleoperation loop
    gripper_left_command = JointSingleCommand(name='gripper')
    gripper_right_command = JointSingleCommand(name='gripper')
    while rclpy.ok():
        # sync joint positions
        leader_left_state_joints = leader_bot_left.core.joint_states.position[:6]
        leader_right_state_joints = leader_bot_right.core.joint_states.position[:6]
        follower_bot_left.arm.set_joint_positions(leader_left_state_joints, blocking=False)
        follower_bot_right.arm.set_joint_positions(leader_right_state_joints, blocking=False)
        # sync gripper positions
        gripper_left_command.cmd = teleop_gripper_command(
            leader_bot_left.core.joint_states.position[6],
            TELEOP_GRIPPER_JOINT_CLOSE_LEFT,
        )
        gripper_right_command.cmd = teleop_gripper_command(
            leader_bot_right.core.joint_states.position[6],
            TELEOP_GRIPPER_JOINT_CLOSE_RIGHT,
        )
        follower_bot_left.gripper.core.pub_single.publish(gripper_left_command)
        follower_bot_right.gripper.core.pub_single.publish(gripper_right_command)
        # sleep DT
        get_interbotix_global_node().get_clock().sleep_for(DT_DURATION)

    lower_followers_to_rest([follower_bot_left, follower_bot_right])
    robot_shutdown(node)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '-g', '--gravity_compensation',
        action='store_true',
        help='If set, gravity compensation will be enabled for the leader robots when teleop starts.',
    )
    main(vars(parser.parse_args()))
