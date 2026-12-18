#!/usr/bin/env python3
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""A ROS 2 node with a scheduled heart: ``ros2 run crom_examples ros2_with_crom_py``.

The ROS 2 part is written as ever: an rclpy node with its subscription (/cmd_vel), its
publisher (/motor/velocity) and its parameter (max_accel), seen by every ROS 2 tool. What
ROS 2 does not give, CROM gives in the same program, without writing a thread and without
making a component: the activities are of the process (D-124), which CROM sees as the
program (/ros2_with_crom_py) and ROS 2 does not see at all::

    control, 500 Hz:   drives a (simulated) motor toward the speed asked on /cmd_vel,
                       within max_accel; brakes when the order is older than 0.2 s
                       (a teleop that died): never a stale order
    ros,     100 Hz:   the rclpy executor, scheduled by CROM as any activity
    report,   10 Hz:   what the motor really does, on /motor/velocity

The ROS 2 side and the loop meet in a crom.Shared: the latest order, written by the
subscription, read by the control loop; nobody waits, there is no lock. Python is never
real time: the same program in C++ (ros2_with_crom) asks for it.

    ros2_with_crom_py          until Ctrl-C
    ros2_with_crom_py 30       stop after 30 reports (3 s)

    ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.5}}}"
    ros2 topic echo /motor/velocity
    crom ps                                           # /ros2_with_crom_py:control, 500 Hz
    crom lifecycle set /ros2_with_crom_py deactivate  # the loop stops, the motor braked
"""

import sys

import crom
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def say(line):
    # One write per line: the activities print from their own threads.
    sys.stdout.write(line + '\n')
    sys.stdout.flush()


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    reports = numbers[0] if numbers else None
    # CROM takes Ctrl-C: it stops every activity in order.
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    # The ROS 2 node, as any.
    node = rclpy.create_node('motor_bridge')
    max_accel = node.declare_parameter('max_accel', 2.0).value  # m/s²
    velocity = node.create_publisher(TwistStamped, '/motor/velocity', 10)

    # Where the two meet: the latest order and the latest state of the motor, with their
    # memory taken now.
    Order = crom.message('geometry_msgs/msg/TwistStamped')
    Stamp = crom.message('builtin_interfaces/msg/Time')
    order = crom.Shared('order', Order, capacity=256)
    state = crom.Shared('state', Order, capacity=256)
    order_writer, order_reader = order.writer(), order.reader()
    state_writer, state_reader = state.writer(), state.reader()

    # What a teleop or a planner asks, stamped when it arrives: its age is ours to judge.
    def on_order(asked):
        arrived = Order()
        arrived.header.stamp = crom.now().to_msg(Stamp)
        arrived.twist.linear.x = asked.twist.linear.x
        order_writer.publish(arrived)

    subscription = node.create_subscription(TwistStamped, '/cmd_vel', on_order, 10)  # noqa: F841

    # The motor: its speed, only the control loop touches it while it runs.
    speed = 0.0
    braking = False
    brakes = 0
    too_old = crom.Duration(0.2)
    period = 0.002

    def control_step(cycle):
        nonlocal speed, braking, brakes
        asked = order_reader.get()
        fresh = asked is not None and cycle.now - crom.Time.from_msg(asked.header.stamp) < too_old
        if not fresh and not braking and speed != 0.0:
            brakes += 1
        braking = not fresh
        wanted = asked.twist.linear.x if fresh else 0.0
        most = max_accel * period
        speed += min(max(wanted - speed, -most), most)
        now_state = Order()
        now_state.header.stamp = cycle.now.to_msg(Stamp)
        now_state.twist.linear.x = speed
        state_writer.publish(now_state)

    # ROS 2 itself, scheduled by CROM: its callbacks run in this activity's steps.
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def ros_step(cycle):
        executor.spin_once(timeout_sec=0.0)

    def report_step(cycle):
        now_state = state_reader.get()
        if now_state is not None:
            told = TwistStamped()
            told.header.stamp.sec = now_state.header.stamp.sec
            told.header.stamp.nanosec = now_state.header.stamp.nanosec
            told.twist.linear.x = now_state.twist.linear.x
            velocity.publish(told)
            say(f'Report {cycle.number}: speed {now_state.twist.linear.x:.2f} m/s'
                + (' (no fresh order: braking)' if braking else ''))
        if reports is not None and cycle.number >= reports:
            cycle.stop()

    control = crom.activity(
        'control', control_step, period=period, deadline=0.001,
        inputs=[order_reader, state_writer])
    ros = crom.activity('ros', ros_step, hz=100.0, inputs=[order_writer])
    report = crom.activity('report', report_step, hz=10.0, inputs=[state_reader])

    # The life cycle of the process (`crom lifecycle set /ros2_with_crom_py ...`): out of
    # work, braked.
    def on_transition(transition):
        nonlocal speed
        if transition in ('deactivate', 'shutdown'):
            speed = 0.0
        return True

    try:
        done = crom.run([control, ros, report], start='active', on_transition=on_transition)
        say(f'Stopped: {done.activities[0].steps} control steps, '
            f'{done.activities[0].deadline_misses} late, {brakes} brakes')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        sys.exit(f'ros2_with_crom: {error}')
