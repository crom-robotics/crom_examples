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

"""A component with two activities: ``ros2 run crom_examples activities_py``.

A wheel base that commands its motors every 2 ms and plans every 100 ms. Each activity runs
in a thread CROM makes; nobody writes a thread, a lock or a barrier::

    control, 500 Hz:   writes /wheels/command (only this activity may), at the speed
                       plan last decided, and brakes when it is told to
    plan,     10 Hz:   decides the speed (a shared state) and, once, says "brake"
                       (a mailbox)

One life cycle for both: ``crom lifecycle set /base deactivate`` stops them, with no step of
either in progress while it happens, and ``activate`` starts them again.

    activities_py          until Ctrl-C
    activities_py 10       stop after 10 plans

``crom ps`` shows ``/base``, ``/base:control`` and ``/base:plan``, each with its rate.
"""

import sys

import crom


def say(line):
    # One write per line: the two activities print from their own threads.
    sys.stdout.write(line + '\n')
    sys.stdout.flush()


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    plans = numbers[0] if numbers else None
    String = crom.message('example_interfaces/msg/String')
    base = crom.Component('base')
    motors = base.connect_out(String, '/wheels/command')
    # What plan decides and control applies: the latest wins, nobody waits. Its memory is
    # taken now: room for a text of up to 64 bytes.
    speed = crom.Shared('speed', String, capacity=64)
    # What plan tells control once: each notice arrives once, in order.
    notices = crom.Mailbox('notices', String, 4, prototype=String(data='brake'))
    speed_writer, speed_reader = speed.writer(), speed.reader()
    sender, receiver = notices.sender(), notices.receiver()
    commands = 0

    def control_step(cycle):
        nonlocal commands
        for notice in receiver.drain():
            say(f'Control: {notice.data} at command {cycle.number}')
        # The same speed for the whole step, whatever plan decides meanwhile.
        at = speed_reader.get()
        motors.set(String(data=f'command {cycle.number} at speed {at.data if at else "0.0"}'))
        commands += 1

    def plan_step(cycle):
        speed_writer.publish(String(data=f'{cycle.number / 10.0:.1f}'))
        if cycle.number == 3 and not sender.send(String(data='brake')):
            say('Plan: no room for the notice')
        say(f'Plan {cycle.number}: {commands} commands so far')
        if plans is not None and cycle.number >= plans:
            cycle.stop()

    # What goes with the step is this activity's from now on.
    control = base.activity('control', control_step, period=0.002,
                            inputs=[motors, speed_reader, receiver])
    plan = base.activity('plan', plan_step, hz=10.0, inputs=[speed_writer, sender])
    # Both run until one ends (here, plan): the other ends with it.
    reports = crom.run(base, [control, plan])
    say(f'Stopped: {reports.activities[1].steps} plans, {reports.activities[0].steps} commands')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        sys.exit(f'activities: {error}')
