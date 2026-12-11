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

"""A component with a fast loop and a slow one: ``ros2 run crom_examples two_rates_py``.

A controller that plans five times per second, and commands fifty times per second on what
a sensor reads a hundred times per second. CROM makes the threads::

    fast, 100 Hz (a loop):     sensor, then controller (its cycles "fast", at 50 Hz)
    plan,   5 Hz (an activity of the controller)

One life cycle for all of it, driven by the controller: ``crom lifecycle set /controller
deactivate`` stops both, with no step in progress while it happens.

    two_rates_py          until Ctrl-C
    two_rates_py 10       stop after 10 plans

``crom ps`` shows ``/controller``, ``/controller:plan``, ``/controller:fast`` and
``/sensor``, each with its rate, and the loop each one runs in.
"""

import sys

import crom


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    plans = numbers[0] if numbers else None
    sensor = crom.Component('sensor')
    controller = crom.Component('controller')
    counts = {'readings': 0, 'commands': 0}

    def read(_cycle):
        counts['readings'] += 1

    def command(_cycle):
        counts['commands'] += 1

    # The fast loop: the sensor reads, then the controller commands on what it read.
    fast = crom.Loop('fast', hz=100.0)
    fast.add(sensor, read)
    # The controller in other cycles than its main ones: half as often as the sensor.
    fast.add(controller, command, cycle='fast', hz=50.0)

    def plan(cycle):
        print(
            f'Plan {cycle.number}: {counts["commands"]} commands on {counts["readings"]} '
            'readings so far', flush=True)
        if plans is not None and cycle.number >= plans:
            cycle.stop()

    # The slow part: an activity of the controller.
    planning = controller.activity('plan', plan, hz=5.0)

    # Both run until one ends (here, plan): the other ends with it.
    reports = crom.run(controller, [planning], [fast])
    _whole, stages = reports.loops[0]
    print(
        f'Stopped: {reports.activities[0].steps} plans, {stages[1].steps} commands on '
        f'{stages[0].steps} readings', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'two_rates: {error}', file=sys.stderr)
        sys.exit(1)
