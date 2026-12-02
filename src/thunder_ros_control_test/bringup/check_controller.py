#!/usr/bin/env python3
"""Closed-loop check of a generated controller (run with the Gazebo launch up).

1. a trajectory over the limits is rejected (the reference does not move);
2. one point (final state at rest + time): +0.3 rad on every joint in 3 s, then hold;
3. several points with velocities, back to the start;
4. header.stamp = now (simulation time): one point, as 2;
5. header.stamp 1.5 s in the past, first point at 1 s: warning, the reference jumps onto the trajectory;
6. header.stamp 10 s in the past, last point at 2 s: rejected (ends in the past);
7. dense positions only (every 10 ms): the controller fills velocities and accelerations with a cubic spline;
8. the motion of 2 and back with adaptation on: par_REG must change and stay finite;
9. FollowJointTrajectory (adaptation off): success, cancel, preemption by the topic, goal tolerance violated,
   goal over the limits rejected;
10. model services and topics (example config: services M, G, q, par_REG, q_max; topic G at 100 Hz):
   get_M, get_q, the G topic rate, set_par_REG reaches the estimate, set_q_max reaches the trajectory check.
11. accelerations above ddq_max (10 rad/s^2 in the example) are accepted and clamped: 0.3 rad in 0.35 s
   (peak 14.1 rad/s^2, 1.6 rad/s): max |ddq_d| must stay at 10, the reference must reach the target.
12. a goal with 1000 points (5 s every 5 ms, positions and velocities; no fixed capacity any more).
Phases 1-6 and 8 give zero velocities at the waypoints (positions only would get the spline, which does not stop).
Prints the tracking error of each phase.
"""
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.duration import Duration as RclDuration
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance, JointTrajectoryControllerState
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from thunder_franka_interfaces.msg import Float32Array
from thunder_franka_interfaces.srv import GetValue, SetValue
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def duration(t):
    return Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


class Checker(Node):
    def __init__(self, controller):
        # stamps on the controller manager's clock: simulation time in Gazebo
        super().__init__('check_controller', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.state = None
        self.par = None
        self.errors = []
        self.accelerations = []   # reference accelerations
        self.create_subscription(JointTrajectoryControllerState, f'/{controller}/controller_state', self.on_state, 10)
        self.create_subscription(Float64MultiArray, f'/{controller}/par_REG', self.on_par, 10)
        self.publisher = self.create_publisher(JointTrajectory, f'/{controller}/joint_trajectory', 10)
        self.adaptation = self.create_client(SetBool, f'/{controller}/set_adaptation')
        self.action = ActionClient(self, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory')

    def on_state(self, msg):
        self.state = msg
        self.errors.append(np.array(msg.error.positions))
        self.accelerations.append(np.array(msg.reference.accelerations))

    def on_par(self, msg):
        self.par = np.array(msg.data)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def trajectory(self, points, stamp_offset=None):
        msg = JointTrajectory()
        if stamp_offset is not None:   # header.stamp = now + offset [s]
            msg.header.stamp = (self.get_clock().now() + RclDuration(seconds=stamp_offset)).to_msg()
        msg.joint_names = list(self.state.joint_names)
        for q, dq, t in points:
            point = JointTrajectoryPoint(positions=list(q), time_from_start=duration(t))
            if dq is not None:
                point.velocities = list(dq)
            msg.points.append(point)
        return msg

    def send(self, points, stamp_offset=None):
        self.publisher.publish(self.trajectory(points, stamp_offset))

    def wait(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
        return future.result() if future.done() else None

    def send_goal(self, points, goal_tolerance=None, goal_time=0.0):
        """Returns the goal handle (None if rejected) and the time it was sent."""
        goal = FollowJointTrajectory.Goal(trajectory=self.trajectory(points))
        if goal_tolerance is not None:
            goal.goal_tolerance = [JointTolerance(name=name, position=goal_tolerance) for name in self.state.joint_names]
        goal.goal_time_tolerance = duration(goal_time)
        handle = self.wait(self.action.send_goal_async(goal), 5.0)
        return (handle if handle is not None and handle.accepted else None), time.monotonic()

    def result(self, handle, seconds):
        """(status, error_code, error_string, seconds waited) or None on timeout."""
        start = time.monotonic()
        response = self.wait(handle.get_result_async(), seconds)
        if response is None:
            return None
        return response.status, response.result.error_code, response.result.error_string, time.monotonic() - start

    def phase(self, name, seconds):
        self.errors = []
        self.accelerations = []
        self.spin_for(seconds)
        e = np.abs(np.array(self.errors))
        print(f'{name}: {len(e)} samples, max |e| per joint [mrad] {np.round(1e3 * e.max(axis=0), 2)}, '
              f'final |e| [mrad] {np.round(1e3 * e[-1], 2)}')
        return e


def main():
    rclpy.init()
    node = Checker(sys.argv[1] if len(sys.argv) > 1 else 'franka_controller')
    while node.state is None or node.par is None:
        node.spin_for(0.1)
    node.spin_for(2.0)   # settle after activation
    q0 = np.array(node.state.reference.positions)
    print('reference at start [rad]', np.round(q0, 4))

    # 1. over the limits: 1.5 rad in 0.5 s peaks at 5.6 rad/s and 34.6 rad/s^2
    rest = np.zeros(len(q0))
    node.send([(q0 + np.r_[1.5, np.zeros(len(q0) - 1)], rest, 0.5)])
    node.spin_for(1.0)
    moved = np.abs(np.array(node.state.reference.positions) - q0).max()
    print(f'1. rejected trajectory: reference moved by {moved:.2e} rad (expected 0)')

    # 2. one point
    q1 = q0 + 0.3
    node.send([(q1, rest, 3.0)])
    node.phase('2. one point, motion + 1 s hold', 4.0)
    print('   reference at the end - target [rad]', np.round(np.array(node.state.reference.positions) - q1, 6))

    # 3. several points with velocities, back to q0
    mid = 0.5 * (q0 + q1)
    node.send([(mid, -0.1 * np.ones(len(q0)), 2.0), (q0, None, 4.0)])
    node.phase('3. two points, motion + 1 s hold', 5.0)

    # 4. stamp = now
    node.send([(q1, rest, 3.0)], stamp_offset=0.0)
    node.phase('4. stamp now, one point, motion + 1 s hold', 4.0)
    print('   reference at the end - target [rad]', np.round(np.array(node.state.reference.positions) - q1, 6))

    # 5. stamp 1.5 s ago, first point at 1 s: the reference jumps onto the second segment
    before = np.array(node.state.reference.positions)
    node.send([(q1 - 0.05, rest, 1.0), (q0, rest, 3.0)], stamp_offset=-1.5)
    node.spin_for(0.05)
    jump = np.abs(np.array(node.state.reference.positions) - before).max()
    print(f'5. stamp 1.5 s ago: reference moved by {jump:.4f} rad in 0.05 s (a jump of about 0.05 + quintic progress)')
    node.phase('   then motion + 1 s hold', 2.5)

    # 6. ends in the past
    before = np.array(node.state.reference.positions)
    node.send([(q1, rest, 1.0), (q0, rest, 2.0)], stamp_offset=-10.0)
    node.spin_for(1.0)
    print(f'6. ends in the past: reference moved by {np.abs(np.array(node.state.reference.positions) - before).max():.2e} rad (expected 0)')

    # 7. dense positions only: q0 + 0.15 (1 - cos(pi t)) every 10 ms for 2 s, from and back to q0 at rest.
    #    True peaks 0.47 rad/s, 1.48 rad/s^2; zero velocities at the waypoints would give hundreds of rad/s^2.
    times = 0.01 * np.arange(1, 201)
    node.send([(q0 + 0.15 * (1.0 - np.cos(np.pi * t)), None, t) for t in times])
    node.phase('7. dense positions only, motion + 1 s hold', 3.0)
    print(f'   max |ddq_d| [rad/s^2] {np.abs(np.array(node.accelerations)).max():.2f} (curve: 1.48)')

    # 8. adaptation on, same motion forth and back
    par_before = node.par.copy()
    future = node.adaptation.call_async(SetBool.Request(data=True))
    rclpy.spin_until_future_complete(node, future)
    node.send([(q1, rest, 3.0), (q0, rest, 6.0)])
    node.phase('8. adaptation on, motion + 1 s hold', 7.0)
    change = np.abs(node.par - par_before)
    print(f'   par_REG: max |change| {change.max():.3e}, finite: {np.isfinite(node.par).all()}, '
          f'entries changed: {(change > 0).sum()} of {len(change)}')

    # 9. FollowJointTrajectory, adaptation off
    future = node.adaptation.call_async(SetBool.Request(data=False))
    rclpy.spin_until_future_complete(node, future)
    node.action.wait_for_server(timeout_sec=5.0)
    names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
             GoalStatus.STATUS_CANCELED: 'CANCELED'}

    def show(label, outcome):
        if outcome is None:
            print(f'9{label}: no result (timeout)')
        else:
            status, code, text, waited = outcome
            print(f'9{label}: {names.get(status, status)}, error_code {code}, "{text}", result after {waited:.2f} s')

    handle, _ = node.send_goal([(q1, rest, 2.0)])
    show('a. goal, +0.3 rad in 2 s (expected SUCCEEDED, code 0, about 2 s)', node.result(handle, 10.0))

    handle, _ = node.send_goal([(q0, rest, 3.0)])
    node.spin_for(1.0)
    node.wait(handle.cancel_goal_async(), 5.0)
    outcome = node.result(handle, 5.0)
    before = np.array(node.state.reference.positions)
    node.spin_for(0.5)
    moved = np.abs(np.array(node.state.reference.positions) - before).max()
    still = np.abs(np.array(node.state.reference.velocities)).max()
    show('b. cancel after 1 s (expected CANCELED)', outcome)
    print(f'   then the reference moved {moved:.2e} rad in 0.5 s, |dq_d| max {still:.2e} (expected 0, 0)')

    handle, _ = node.send_goal([(q0, rest, 3.0)])
    node.spin_for(0.5)
    node.send([(q1, rest, 2.0)])
    show('c. topic message 0.5 s into the goal (expected ABORTED, code -1, preempted)', node.result(handle, 5.0))
    node.spin_for(2.5)

    handle, _ = node.send_goal([(q0, rest, 2.0)], goal_tolerance=1e-6, goal_time=0.2)
    show('d. goal tolerance 1e-6 rad, goal_time_tolerance 0.2 s (expected ABORTED, code -5, about 2.2 s)',
         node.result(handle, 10.0))

    handle, _ = node.send_goal([(q0 + np.r_[1.5, np.zeros(len(q0) - 1)], rest, 0.5)])
    print(f'9e. goal over the limits: {"rejected" if handle is None else "ACCEPTED"} (expected rejected)')

    # 9f. as MoveIt: first point = start state at time 0, then points every 0.1 s with velocities
    start = np.array(node.state.reference.positions)
    times = 0.1 * np.arange(0, 41)
    path = [(start + 0.15 * (1 - np.cos(np.pi * t / 4.0)), 0.15 * np.pi / 4.0 * np.sin(np.pi * t / 4.0) * np.ones(len(q0)), t)
            for t in times]
    path[0] = (np.array(node.state.feedback.positions), np.zeros(len(q0)), 0.0)    # MoveIt: the measured state
    handle, _ = node.send_goal(path)
    print(f'9f. MoveIt-like goal, first point at t = 0: {"accepted" if handle else "REJECTED"}')
    if handle:
        show('f. (expected SUCCEEDED after about 4 s)', node.result(handle, 10.0))

    # 10. model services and topics
    controller = sys.argv[1] if len(sys.argv) > 1 else 'franka_controller'

    def get(name, inputs=()):
        client = node.create_client(GetValue, f'/{controller}/get_{name}')
        client.wait_for_service(timeout_sec=5.0)
        return np.array(node.wait(client.call_async(GetValue.Request(input=list(inputs))), 5.0).value)

    def set_value(name, value):
        client = node.create_client(SetValue, f'/{controller}/set_{name}')
        client.wait_for_service(timeout_sec=5.0)
        return node.wait(client.call_async(SetValue.Request(value=[float(v) for v in value])), 5.0)

    n = len(q0)
    M = get('M').reshape(n, n)
    print(f'10a. get_M: {M.size} values, symmetric to {np.abs(M - M.T).max():.1e}, min diagonal {np.diag(M).min():.3f}')
    q = get('q')
    print(f'10b. get_q - feedback q: {np.abs(q - np.array(node.state.feedback.positions)).max():.1e} rad')
    stamps = []
    sub = node.create_subscription(Float32Array, f'/{controller}/G', lambda m: stamps.append((time.monotonic(), len(m.data))), 10)
    node.spin_for(2.0)
    node.destroy_subscription(sub)
    rate = (len(stamps) - 1) / (stamps[-1][0] - stamps[0][0]) if len(stamps) > 1 else 0.0
    print(f'10c. topic G: {len(stamps)} messages in 2 s, {rate:.1f} Hz (wall time), {stamps[-1][1] if stamps else 0} values')

    pi = get('par_REG')
    changed = pi.copy(); changed[10] *= 1.5   # mass of the first moving link
    answer = set_value('par_REG', changed)
    node.spin_for(0.2)
    print(f'10d. set_par_REG: success {answer.success} "{answer.message}", |published pi_hat - set| '
          f'{np.abs(node.par - changed).max():.1e} (float32)')
    set_value('par_REG', pi)

    q_max = get('q_max')
    lower = q_max.copy(); lower[0] = node.state.reference.positions[0] + 0.1
    answer = set_value('q_max', lower)
    here = np.array(node.state.reference.positions)
    node.send([(here + 0.3, rest, 2.0)])
    node.spin_for(0.5)
    moved = np.abs(np.array(node.state.reference.positions) - here).max()
    print(f'10e. set_q_max (joint 0 at +0.1 rad): success {answer.success}; +0.3 rad trajectory: reference moved {moved:.1e} rad (expected 0, rejected)')
    set_value('q_max', q_max)
    node.send([(here + 0.3, rest, 2.0)])
    node.spin_for(3.0)
    print(f'    q_max restored: the same trajectory moved the reference by {np.abs(np.array(node.state.reference.positions) - here).max():.3f} rad (expected 0.3)')

    # 11. accelerations above ddq_max: clamped, not rejected
    here = np.array(node.state.reference.positions)
    target = here + 0.3 * np.where(here > q0 + 1e-3, -1.0, 1.0)
    node.send([(target, rest, 0.35)])
    node.phase('11. 0.3 rad in 0.35 s, ddq above the limit, + 0.65 s hold', 1.0)
    print(f'    max |ddq_d| [rad/s^2] {np.abs(np.array(node.accelerations)).max():.3f} (limit 10, unclamped 14.1); '
          f'reference - target at the end [rad] {np.abs(np.array(node.state.reference.positions) - target).max():.1e}')

    # 12. long trajectory
    start = np.array(node.state.reference.positions)
    sign = np.where(start > q0 + 1e-3, -1.0, 1.0)
    times = np.linspace(0.0, 5.0, 1000)
    path = [(start + sign * 0.1 * (1 - np.cos(2 * np.pi * t / 5.0)), sign * 0.1 * 2 * np.pi / 5.0 * np.sin(2 * np.pi * t / 5.0), t)
            for t in times]
    sent = time.monotonic()
    handle, _ = node.send_goal(path)
    print(f'12. 1000-point goal: {"accepted" if handle else "REJECTED"} after {time.monotonic() - sent:.3f} s (build and limit check)')
    if handle:
        outcome = node.result(handle, 15.0)
        print('    no result (timeout)' if outcome is None else
              f'    {names.get(outcome[0], outcome[0])}, error_code {outcome[1]}, result after {outcome[3]:.2f} s (expected SUCCEEDED, about 5 s)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
