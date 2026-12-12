"""Test the genuine Jazzy controller and Isaac topic hardware on a CPU host."""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from mobile_manipulator_set.model import ARM, HOME
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


def run(output):
    node = rclpy.create_node('fake_isaac_feedback')
    state = node.create_publisher(JointState, '/robot1/joint_states', 10)
    action = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    positions = dict(zip(ARM, HOME))
    positions['gripper_finger_joint'] = 0.0
    commands = []
    stream_feedback = True
    results = {}

    def publish():
        if stream_feedback:
            names = list(reversed(positions))
            state.publish(JointState(header=JointState().header, name=names,
                                     position=[positions[name] for name in names]))

    def receive(msg):
        commands.append((time.monotonic(), list(msg.name), list(msg.position)))
        positions.update(zip(msg.name, msg.position))

    subscription = node.create_subscription(JointState, '/robot1/joint_command', receive, 10)
    timer = node.create_timer(0.01, publish)

    def wait(predicate, timeout, label):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= end:
                raise RuntimeError(f'Timeout: {label}')
            rclpy.spin_once(node, timeout_sec=0.02)

    def goal(angle, seconds):
        request = FollowJointTrajectory.Goal()
        request.trajectory.joint_names = [ARM[0]]
        request.trajectory.points = [JointTrajectoryPoint(
            positions=[angle], time_from_start=Duration(sec=seconds))]
        sent = action.send_goal_async(request)
        wait(sent.done, 5, 'goal acceptance')
        handle = sent.result()
        assert handle.accepted
        return handle

    def cli(argv):
        with (output / 'controller-setup.log').open('a') as stream:
            process = subprocess.Popen(argv, stdout=stream, stderr=subprocess.STDOUT)
            try:
                wait(lambda: process.poll() is not None, 35, 'controller setup')
                assert process.returncode == 0, argv
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=5)

    try:
        wait(lambda: state.get_subscription_count() > 0, 25, 'hardware subscription')
        # Keep feeding while the hardware transitions from inactive to active.
        wait(lambda: node.count_publishers('/robot1/joint_command') > 0, 10, 'hardware configured')
        end = time.monotonic() + 0.3
        wait(lambda: time.monotonic() >= end, 1, 'initial samples')
        cli(['ros2', 'run', 'controller_manager', 'hardware_spawner', '--activate', 'IsaacRobot1'])
        cli(['ros2', 'run', 'controller_manager', 'spawner', 'arm_controller'])
        wait(action.server_is_ready, 10, 'JTC action server')
        wait(lambda: bool(commands), 5, 'hardware command')
        _, names, initial = commands[-1]
        assert names == ARM and max(abs(a - b) for a, b in zip(initial, HOME)) < 1e-6
        results['mapping'] = {'command_names': names, 'initial_positions': initial,
                              'feedback_order': list(reversed(positions))}
        succeeded = goal(HOME[0] + 0.02, 2).get_result_async()
        wait(succeeded.done, 8, 'trajectory completion')
        outcome = succeeded.result()
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED and outcome.result.error_code == 0
        assert abs(positions[ARM[0]] - 0.02) < 0.01
        results['completed'] = {'status': outcome.status, 'error_code': outcome.result.error_code,
                                'position_rad': positions[ARM[0]]}

        handle = goal(0.06, 4)
        wait(lambda: positions[ARM[0]] > 0.022, 3, 'movement before cancellation')
        canceled = handle.cancel_goal_async()
        wait(canceled.done, 5, 'cancel response')
        assert len(canceled.result().goals_canceling) == 1
        result = handle.get_result_async()
        wait(result.done, 5, 'canceled result')
        assert result.result().status == GoalStatus.STATUS_CANCELED
        ended = time.monotonic() + 0.5
        wait(lambda: time.monotonic() >= ended, 1, 'hold after cancellation')
        assert positions[ARM[0]] < 0.045
        results['canceled'] = {'status': result.result().status, 'hold_rad': positions[ARM[0]]}

        result = goal(0.06, 5).get_result_async()
        stream_feedback = False
        wait(result.done, 8, 'terminal result after feedback loss')
        assert result.result().status != GoalStatus.STATUS_SUCCEEDED
        count = len(commands)
        ended = time.monotonic() + 0.5
        wait(lambda: time.monotonic() >= ended, 1, 'command suppression after feedback loss')
        assert count == len(commands)
        results['feedback_loss'] = {'status': result.result().status,
                                    'error_code': result.result().result.error_code,
                                    'commands_after_stop': len(commands) - count}
    finally:
        (output / 'observations.json').write_text(json.dumps(results, indent=2) + '\n')
        node.destroy_timer(timer)
        node.destroy_subscription(subscription)
        node.destroy_node()


def main():
    output = Path(sys.argv[1]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    with (output / 'launch.log').open('w') as stream:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'front_arm_isaac', 'robot1.launch.py',
             'moveit:=false', 'use_sim_time:=false'],
            stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rclpy.init()
            run(output)
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
            (output / 'launch-exit.txt').write_text(f'{launch.returncode}\n')


if __name__ == '__main__':
    main()
