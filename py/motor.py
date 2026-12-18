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

"""A motor loop on a schedule, in a program that is not a component.

``ros2 run crom_examples motor_py``

A program of yours takes from CROM a schedule, a deadline and ``crom ps`` for some of its
code, without making a component: its activities are of the process, which CROM sees as
the program (``/motor_py``) and ROS 2 does not see at all. Nobody writes a thread or a
lock::

    control, 500 Hz:   drives a (simulated) motor toward the speed last asked, within
                       2 m/s²; brakes when the last order is older than 0.2 s
    teleop,   10 Hz:   whoever gives the orders: asks for 0.5 m/s for two seconds,
                       and then goes silent (a teleop that died)
    report,   10 Hz:   says what the motor really does

The orders reach the loop through a mailbox, and what the motor does leaves it through a
shared state: nobody waits. ``ros2_with_crom_py`` is this loop inside a ROS 2 node. Python
is never real time: the same program in Rust, C++ or Ada asks for it.

    motor_py          until Ctrl-C
    motor_py 30       stop after 30 reports (3 s)

    crom ps                                 # /motor_py:control at 500 Hz, late cycles
    crom lifecycle set /motor_py deactivate # the loop stops, the motor braked
"""

import sys

import crom


def say(line):
    # One write per line: the activities print from their own threads.
    sys.stdout.write(line + '\n')
    sys.stdout.flush()


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    reports = numbers[0] if numbers else None
    String = crom.message('example_interfaces/msg/String')

    # The orders, each once and in order, and the latest state of the motor: their memory
    # is taken now.
    orders = crom.Mailbox('orders', String, 8, prototype=String(data='0.00'))
    state = crom.Shared('state', String, capacity=64)
    sender, receiver = orders.sender(), orders.receiver()
    state_writer, state_reader = state.writer(), state.reader()

    # The motor: its speed, in m/s. Only the control loop changes it while it runs.
    speed = 0.0
    too_old = crom.Duration(0.2)
    wanted = 0.0
    asked_at = None

    def control_step(cycle):
        nonlocal speed, wanted, asked_at
        # The same instant for the whole step.
        now = cycle.now
        for order in receiver.drain():
            wanted = float(order.data)
            asked_at = now
        # Never a stale order: without a recent one, brake.
        fresh = asked_at is not None and now - asked_at < too_old
        target = wanted if fresh else 0.0
        most = 2.0 * 0.002
        speed += min(max(target - speed, -most), most)
        state_writer.publish(String(data=f'{speed:.2f}'))

    # Whoever gives the orders: here, a teleop that dies after two seconds.
    def teleop_step(cycle):
        if cycle.number <= 20 and not sender.send(String(data='0.50')):
            say('Teleop: no room for the order')

    # What the motor really does, ten times per second.
    def report_step(cycle):
        now_state = state_reader.get()
        if now_state is not None:
            say(f'Report {cycle.number}: speed {now_state.data} m/s')
        if reports is not None and cycle.number >= reports:
            cycle.stop()

    # The control loop: every 2 ms, done within 1 ms.
    control = crom.activity(
        'control', control_step, period=0.002, deadline=0.001, inputs=[receiver, state_writer])
    teleop = crom.activity('teleop', teleop_step, hz=10.0, inputs=[sender])
    report = crom.activity('report', report_step, hz=10.0, inputs=[state_reader])

    # The life cycle of the process (`crom lifecycle set /motor_py ...`): out of work, braked.
    def on_transition(transition):
        nonlocal speed
        if transition in ('deactivate', 'shutdown'):
            speed = 0.0
        return True

    done = crom.run([control, teleop, report], start='active', on_transition=on_transition)
    say(f'Stopped: {done.activities[0].steps} control steps, '
        f'{done.activities[0].deadline_misses} late')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        sys.exit(f'motor: {error}')
