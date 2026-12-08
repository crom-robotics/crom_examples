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

"""
Components that live as one: ``ros2 run crom_examples group_py``.

A robot leads; its base and its arm follow it, each with its own code for the
transitions. Going up the robot goes first and then the base and the arm; going down,
the other way round. If one refuses to go up, the ones that went are taken back.

The arm refuses to be activated the first time: it is not calibrated yet. So the group
starts inactive, and is taken further from outside::

    crom lifecycle set /robot activate
    crom lifecycle set /robot shutdown
"""

import sys

import crom


def member(who):
    """Return the code of a member: it says what it is asked, and accepts."""
    def on_transition(name):
        print(f'{who}: {name}', flush=True)
        return True
    return on_transition


def main():
    robot, base, arm = crom.Component('robot'), crom.Component('base'), crom.Component('arm')
    base.follow_with(robot, member('base'))
    calibrated = []

    def arm_code(name):
        print(f'arm: {name}', flush=True)
        if name == 'activate' and not calibrated:
            calibrated.append(True)
            print('arm: not calibrated yet: refused (calibrated now)', flush=True)
            return False
        return True

    arm.follow_with(robot, arm_code)

    # Configured by hand; the cycles of the robot try to activate it, and the arm says no.
    robot.transition('configure', member('robot'))
    print('Waiting to be activated: crom lifecycle set /robot activate', flush=True)
    report = robot.run(
        lambda cycle: print(f'robot: cycle {cycle.number}', flush=True), hz=2,
        on_transition=member('robot'))
    # Ended another way (Ctrl-C): the group is shut down all the same, in order.
    if robot.state != 'finalized':
        robot.transition('shutdown', member('robot'))
    print(f'Stopped: {report.steps} cycles', flush=True)


if __name__ == '__main__':
    try:
        main()
    except crom.Error as error:
        print(f'group: {error}', file=sys.stderr)
        sys.exit(1)
