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

"""A robot that configures itself again without ending its run: ``ros2 run crom_examples run_reconfigure_py``.

A planner runs in a chain of 100 Hz at the rate its configuration says: the parameter
``rate``, 5 Hz. After a second the robot finds that it is too slow and asks for a moment
with no step in progress; in it, it goes down, sets the parameter, and comes up again.
The chain goes on as it was, and the planner runs at its new rate::

    100 Hz (a chain):  watch (asks for the change in its cycle 100), then plan (at `rate`)

    run_reconfigure_py          until Ctrl-C
    run_reconfigure_py 200      stop after 200 cycles of the chain

``crom lifecycle set /robot ...`` asked from outside meanwhile waits for the change.
"""

import sys

import crom


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    robot = crom.Component('robot')
    rate = robot.param('rate', 5.0)
    # The plans made before the change, and after it.
    plans = {False: 0, True: 0}
    changed = []

    def configure_again():
        robot.transition('deactivate')
        robot.transition('cleanup')
        rate.set(20.0)
        robot.transition('configure')
        robot.transition('activate')
        changed.append(True)
        print('Configured again: the planner runs at 20 Hz', flush=True)

    def watch(cycle):
        if cycle.number == 100:
            # Never waits: it is done a moment later, with no step in progress.
            robot.when_quiet(configure_again)

    def plan(_cycle):
        plans[bool(changed)] += 1

    # A chain: steps of the robot, in order, in one thread.
    rt = crom.Chain('rt', hz=100.0, max_cycles=numbers[0] if numbers else None)
    rt.add(robot, watch, cycle='watch')
    # The rate is asked each time the robot becomes active.
    rt.add(robot, plan, cycle='plan', hz=rate.get)
    report = crom.run(robot, rt)
    whole = report.chains[0][0]
    print(
        f'Stopped: {whole.steps} cycles, {plans[False]} plans before and {plans[True]} after',
        flush=True)


if __name__ == '__main__':
    crom.init()
    main()
