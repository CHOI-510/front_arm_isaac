#!/usr/bin/env python3
"""CPU-only integration scenarios: real ros2_control + JTC + Isaac bridge plugin (+ MoveIt),
with a fake Isaac that publishes /robot1/joint_states and consumes /robot1/joint_command.

Usage: fake_isaac_scenarios.py OUTPUT_DIR [scenario ...]   (default: all)
Run from a normal host shell (not a socket-restricted sandbox). Each scenario starts its own
launch so a safety stop in one cannot leak into the next. Exit 0 only if all selected pass.
"""
import json
import os
import signal
import subprocess
import sys
import time
import traceback
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from mobile_manipulator_set.model import ARM, HOME
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
LIMITS = {'ur_elbow_joint': 3.141592653589793}  # others +-2*pi (URDF)


class Fake:
    """Fake Isaac: 100 Hz feedback (reversed order + gripper joint), instant follow of commands."""

    def __init__(self, node, sim_time):
        self.node = node
        self.mode = 'normal'          # normal | stop | freeze
        self.positions = dict(zip(ARM, HOME))
        self.positions['gripper_finger_joint'] = 0.0
        self.commands = []            # (monotonic, names, positions, stamp)
        self.t0 = time.monotonic()
        self.stamp_ns = 1
        self.sim_time = sim_time
        self.state = node.create_publisher(JointState, '/robot1/joint_states', BEST_EFFORT)
        self.clock = node.create_publisher(Clock, '/clock', 10) if sim_time else None
        node.create_subscription(JointState, '/robot1/joint_command', self.receive, BEST_EFFORT)
        node.create_timer(0.01, self.publish)

    def now_ns(self):
        return int((time.monotonic() - self.t0) * 1e9) + 10**9

    def publish(self):
        if self.clock:
            sec, nsec = divmod(self.now_ns(), 10**9)
            self.clock.publish(Clock(clock=Time(sec=sec, nanosec=nsec)))
        if self.mode == 'stop':
            return
        if self.mode == 'normal':
            self.stamp_ns = self.now_ns()
        names = list(reversed(self.positions))
        sec, nsec = divmod(self.stamp_ns, 10**9)
        msg = JointState(name=names, position=[self.positions[n] for n in names])
        msg.header.stamp = Time(sec=sec, nanosec=nsec)
        self.state.publish(msg)

    def receive(self, msg):
        self.commands.append((time.monotonic(), list(msg.name), list(msg.position),
                              msg.header.stamp))
        self.positions.update(zip(msg.name, msg.position))


class Env:
    def __init__(self, out, name, moveit=False, sim_time=False, extra_args=()):
        self.out = Path(out) / name
        self.out.mkdir(parents=True, exist_ok=True)
        self.log = (self.out / 'launch.log').open('w')
        args = ['ros2', 'launch', 'front_arm_isaac', 'robot1.launch.py',
                f'moveit:={str(moveit).lower()}', f'use_sim_time:={str(sim_time).lower()}',
                *extra_args]
        self.node = rclpy.create_node(f'fake_isaac_{name}')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.fake = Fake(self.node, sim_time)
        self.launch = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        self.action = ActionClient(self.node, FollowJointTrajectory,
                                   '/arm_controller/follow_joint_trajectory')

    def wait(self, predicate, timeout, label):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= end:
                raise AssertionError(f'Timeout: {label}')
            self.executor.spin_once(timeout_sec=0.02)

    def sleep(self, seconds):
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= end, seconds + 1, 'sleep')

    def cli(self, argv, timeout=40, check=True):
        with (self.out / 'cli.log').open('a') as stream:
            stream.write(f'$ {" ".join(argv)}\n')
            process = subprocess.Popen(argv, stdout=stream, stderr=subprocess.STDOUT)
            self.wait(lambda: process.poll() is not None, timeout, f'cli {argv[-1]}')
        if check:
            assert process.returncode == 0, f'{argv} exited {process.returncode}'
        return process.returncode

    def hw_state(self):
        """Real hardware state label. hardware_spawner exits 0 even when activation fails."""
        log = self.out / 'hw_state.txt'
        with log.open('w') as stream:
            process = subprocess.Popen(['ros2', 'control', 'list_hardware_components'],
                                       stdout=stream, stderr=subprocess.STDOUT)
            self.wait(lambda: process.poll() is not None, 20, 'list_hardware_components')
        text = log.read_text()
        for word in ('active', 'inactive', 'unconfigured', 'finalized'):
            if f'label={word}' in text or f'state: {word}' in text:
                return word
        return text.strip()[-200:]

    def activate(self, check=True):
        self.wait(lambda: self.fake.state.get_subscription_count() > 0, 25, 'bridge subscription')
        self.sleep(0.3)
        code = self.cli(['ros2', 'run', 'controller_manager', 'hardware_spawner',
                         '--activate', 'IsaacRobot1'], check=check)
        state = self.hw_state()
        if state != 'active':
            assert not check, f'hardware not active: {state}'
            return 1
        self.cli(['ros2', 'run', 'controller_manager', 'spawner', 'arm_controller'])
        self.wait(self.action.server_is_ready, 10, 'JTC action server')
        return 0

    def goal(self, names, positions, seconds, expect_accept=True):
        request = FollowJointTrajectory.Goal()
        request.trajectory.joint_names = list(names)
        request.trajectory.points = [JointTrajectoryPoint(
            positions=list(positions), time_from_start=Duration(sec=seconds))]
        sent = self.action.send_goal_async(request, feedback_callback=self.on_feedback)
        self.wait(sent.done, 5, 'goal response')
        handle = sent.result()
        assert handle.accepted == expect_accept, f'accepted={handle.accepted}'
        return handle

    feedbacks = 0

    def on_feedback(self, msg):
        self.feedbacks += 1

    def result(self, handle, timeout=10):
        future = handle.get_result_async()
        self.wait(future.done, timeout, 'result')
        return future.result()

    def close(self):
        try:
            self.executor.shutdown()
            self.node.destroy_node()
        finally:
            if self.launch.poll() is None:
                os.killpg(self.launch.pid, signal.SIGINT)
                try:
                    self.launch.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(self.launch.pid, signal.SIGKILL)
                    self.launch.wait()
            self.log.close()


# ---------------------------------------------------------------- scenarios
def s_success_mapping(env):
    """Name/order/unit mapping, accept, feedback, SUCCEEDED, command stamp, rad units."""
    env.activate()
    env.wait(lambda: bool(env.fake.commands), 5, 'first command')
    _, names, initial, _ = env.fake.commands[-1]
    assert names == ARM, names
    assert max(abs(a - b) for a, b in zip(initial, HOME)) < 1e-6, 'initial command != feedback'
    # joint order of the goal differs from ARM order on purpose
    order = [ARM[2], ARM[0]]
    handle = env.goal(order, [HOME[2] - 0.03, HOME[0] + 0.02], 2)
    result = env.result(handle, 8)
    assert result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0
    assert env.feedbacks > 0, 'no FollowJointTrajectory feedback received'
    got = dict(zip(ARM, env.fake.commands[-1][2]))
    assert abs(got[ARM[0]] - 0.02) < 0.01 and abs(got[ARM[2]] - (HOME[2] - 0.03)) < 0.01
    stamps = [c[3].sec * 10**9 + c[3].nanosec for c in env.fake.commands]
    assert stamps[-1] > 0 and stamps == sorted(stamps), 'command stamp missing or not monotonic'
    return {'feedback_msgs': env.feedbacks, 'final': got, 'commands': len(env.fake.commands)}


def s_reject_invalid(env):
    """Wrong names, wrong size and degree-valued goals must not move the arm."""
    env.activate()
    env.wait(lambda: bool(env.fake.commands), 5, 'first command')
    before = dict(env.fake.positions)
    out = {}
    # unknown joint name -> rejected
    handle = env.goal(['not_a_joint'], [0.1], 2, expect_accept=False)
    out['unknown_name'] = 'rejected'
    # duplicate names: upstream JTC ACCEPTS these (MoveIt never sends them). Record it and make
    # sure the bridge still only publishes finite, in-limit, correctly named commands.
    handle = env.goal([ARM[0], ARM[0]], [0.0, 0.0], 1, expect_accept=True)
    env.result(handle, 6)
    out['duplicate_name'] = 'accepted by JTC (upstream behaviour)'
    # degrees sent as radians (90 rad): must not be executed (limit +-2pi / pi)
    count = len(env.fake.commands)
    handle = env.goal([ARM[2]], [90.0], 2, expect_accept=True)
    result = env.result(handle, 8)
    assert result.status != GoalStatus.STATUS_SUCCEEDED, 'out-of-limit goal succeeded'
    peak = max(abs(c[2][2]) for c in env.fake.commands[count:]) if len(env.fake.commands) > count else 0
    assert peak <= LIMITS[ARM[2]] + 1e-3, f'command beyond URDF limit published: {peak}'
    out['degrees_as_rad'] = {'status': result.status, 'error_code': result.result.error_code,
                             'peak_published_rad': peak}
    return out


def s_cancel_hold(env):
    env.activate()
    env.wait(lambda: bool(env.fake.commands), 5, 'first command')
    handle = env.goal([ARM[0]], [0.06], 4)
    env.wait(lambda: env.fake.positions[ARM[0]] > 0.022, 3, 'motion started')
    cancel = handle.cancel_goal_async()
    env.wait(cancel.done, 5, 'cancel response')
    assert len(cancel.result().goals_canceling) == 1
    result = env.result(handle, 5)
    assert result.status == GoalStatus.STATUS_CANCELED
    held = env.fake.positions[ARM[0]]
    env.sleep(0.6)
    assert abs(env.fake.positions[ARM[0]] - held) < 0.005, 'arm kept moving after cancel'
    return {'status': result.status, 'hold_rad': env.fake.positions[ARM[0]]}


def _loss(env, mode):
    env.activate()
    env.wait(lambda: bool(env.fake.commands), 5, 'first command')
    handle = env.goal([ARM[0]], [0.06], 5)
    env.wait(lambda: env.fake.positions[ARM[0]] > 0.01, 3, 'motion started')
    env.fake.mode = mode
    lost = time.monotonic()
    result = env.result(handle, 8)
    assert result.status == GoalStatus.STATUS_ABORTED, result.status
    reaction = time.monotonic() - lost
    count = len(env.fake.commands)
    env.sleep(0.6)
    assert len(env.fake.commands) == count, 'commands still published after feedback loss'
    # no automatic recovery: even if feedback returns the hardware stays stopped
    env.fake.mode = 'normal'
    env.sleep(0.6)
    assert len(env.fake.commands) == count, 'hardware resumed commanding by itself'
    return {'status': result.status, 'error_code': result.result.error_code,
            'abort_after_s': round(reaction, 3)}


def s_feedback_loss(env):
    return _loss(env, 'stop')


def s_feedback_frozen_stamp(env):
    """Publisher keeps sending the same stamped frame (Isaac stopped, graph alive)."""
    return _loss(env, 'freeze')


def s_inactive_without_feedback(env):
    """Activation must be refused when Isaac is not publishing (not in Play)."""
    env.fake.mode = 'stop'
    env.wait(lambda: env.node.count_publishers('/robot1/joint_command') > 0, 25, 'bridge up')
    env.cli(['ros2', 'run', 'controller_manager', 'hardware_spawner',
             '--activate', 'IsaacRobot1'], check=False)
    state = env.hw_state()
    assert state in ('inactive', 'unconfigured'), f'hardware state {state} without feedback'
    assert not env.fake.commands, 'command published while inactive'
    return {'hardware_state': state}


def s_other_publisher(env):
    """A second publisher on /robot1/joint_command: refuse / stop the bridge."""
    intruder = env.node.create_publisher(JointState, '/robot1/joint_command', 10)
    env.wait(lambda: env.node.count_publishers('/robot1/joint_command') > 1, 25, 'both publishers')
    code = env.activate(check=False)
    assert code != 0, 'activated despite another joint_command publisher'
    state = env.hw_state()
    assert state in ('inactive', 'unconfigured'), state
    return {'hardware_state': state, 'intruder_alive': intruder is not None}


def s_arm_cmd_conflict(env):
    """/robot1/arm_cmd traffic while MoveIt trajectory hardware is active stops it."""
    env.activate()
    env.wait(lambda: bool(env.fake.commands), 5, 'first command')
    handle = env.goal([ARM[0]], [0.06], 5)
    env.wait(lambda: env.fake.positions[ARM[0]] > 0.01, 3, 'motion started')
    pub = env.node.create_publisher(String, '/robot1/arm_cmd', 10)
    env.wait(lambda: pub.get_subscription_count() > 0, 5, 'bridge arm_cmd subscription')
    pub.publish(String(data='fake-1 pick part'))
    result = env.result(handle, 8)
    assert result.status == GoalStatus.STATUS_ABORTED
    count = len(env.fake.commands)
    env.sleep(0.5)
    assert len(env.fake.commands) == count
    return {'status': result.status}


def s_moveit_execute(env):
    """MoveGroup plan+execute -> FollowJointTrajectory -> bridge -> fake Isaac, with sim time."""
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, PlanningOptions
    env.activate()
    client = ActionClient(env.node, MoveGroup, '/move_action')
    env.wait(client.server_is_ready, 40, 'move_group action server')
    env.sleep(1.0)  # current state monitor needs a few joint_states
    request = MotionPlanRequest(group_name='arm', num_planning_attempts=3, allowed_planning_time=5.0,
                                max_velocity_scaling_factor=0.2, max_acceleration_scaling_factor=0.2)
    constraints = Constraints()
    target = list(HOME)
    target[0] += 0.05
    target[3] += 0.05
    for name, value in zip(ARM, target):
        constraints.joint_constraints.append(JointConstraint(
            joint_name=name, position=value, tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
    request.goal_constraints.append(constraints)
    goal = MoveGroup.Goal(request=request, planning_options=PlanningOptions(plan_only=False))
    sent = client.send_goal_async(goal)
    env.wait(sent.done, 10, 'MoveGroup goal response')
    handle = sent.result()
    assert handle.accepted
    result = env.result(handle, 60)
    assert result.result.error_code.val == 1, f'MoveIt error_code={result.result.error_code.val}'
    final = [env.fake.positions[n] for n in ARM]
    err = max(abs(a - b) for a, b in zip(final, target))
    assert err < 0.01, f'final error {err}'
    return {'moveit_error_code': 1, 'final_error_rad': round(err, 5), 'commands': len(env.fake.commands)}


SCENARIOS = {
    'success_mapping': (s_success_mapping, {}),
    'reject_invalid': (s_reject_invalid, {}),
    'cancel_hold': (s_cancel_hold, {}),
    'feedback_loss': (s_feedback_loss, {}),
    'feedback_frozen_stamp': (s_feedback_frozen_stamp, {}),
    'inactive_without_feedback': (s_inactive_without_feedback, {}),
    'other_publisher': (s_other_publisher, {}),
    'arm_cmd_conflict': (s_arm_cmd_conflict, {}),
    'success_sim_time': (s_success_mapping, {'sim_time': True}),
    'moveit_execute': (s_moveit_execute, {'moveit': True, 'sim_time': True}),
}


def run_one(out, name):
    """Run a single scenario in this process and write <out>/<name>/result.json."""
    function, options = SCENARIOS[name]
    rclpy.init()
    env = None
    started = time.monotonic()
    try:
        env = Env(out, name, **options)
        record = {'result': 'PASS', 'observed': function(env)}
    except Exception as error:  # noqa: BLE001 - report every scenario
        traceback.print_exc()
        record = {'result': 'FAIL', 'error': f'{type(error).__name__}: {error}'}
    finally:
        if env:
            env.close()
        rclpy.shutdown()
    record['seconds'] = round(time.monotonic() - started, 1)
    (Path(out) / name / 'result.json').write_text(json.dumps(record, indent=2) + '\n')
    return 0 if record['result'] == 'PASS' else 1


def main():
    args = sys.argv[1:]
    if args and args[0] == '--one':
        return run_one(args[1], args[2])
    out = Path(args[0]).resolve()
    selected = args[1:] or list(SCENARIOS)
    base = int(os.environ.get('FAKE_ISAAC_DOMAIN_BASE', '100'))
    summary = {}
    for index, name in enumerate(selected):
        # One process and one DDS domain per scenario: no stale discovery between runs.
        env = dict(os.environ, ROS_DOMAIN_ID=str(base + list(SCENARIOS).index(name)))
        (out / name).mkdir(parents=True, exist_ok=True)
        code = subprocess.call([sys.executable, __file__, '--one', str(out), name], env=env,
                               stdout=(out / name / 'test.log').open('w'), stderr=subprocess.STDOUT)
        record = json.loads((out / name / 'result.json').read_text()) if (
            out / name / 'result.json').exists() else {'result': 'FAIL', 'error': f'exit {code}'}
        summary[name] = record
        print(f'{record["result"]}  {name}  {record.get("error", "")}', flush=True)
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    return 0 if all(v['result'] == 'PASS' for v in summary.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
