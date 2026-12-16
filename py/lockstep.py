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

"""A simulator that waits for the cycles: ``ros2 run crom_examples lockstep_py``.

Ten cycles per second, each step working for 150 ms (or the milliseconds given): more than
its period, so in real time it cannot keep up. Each second of the domain's time it says how
many cycles ran in it and how long it took on the wall. On the clock of the system, or of a
Gazebo that runs freely, cycles are skipped. With the clock pinned to a Gazebo that cromd
drives in lockstep (``crom clock pin gazebo empty``), the world waits: all ten run in each
second of the simulation, which takes longer on the wall: the 1.5 s of the steps and the
second the world takes to move at its own pace.

    lockstep_py             150 ms per step, for 10 s of the domain's time
    lockstep_py 50 20       50 ms per step (it keeps up), for 20 s
"""

import math
import sys
import time

import crom


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit()]
    work = (numbers[0] if numbers else 150) / 1000.0
    seconds = max(numbers[1], 1) if len(numbers) > 1 else 10
    component = crom.Component('lockstep')
    # The second of the domain's time being counted, its cycles, and when it began on the wall.
    state = {'begin': None, 'second': -1, 'cycles': 0, 'wall': time.monotonic()}

    def step(cycle):
        now = cycle.now.seconds
        if cycle.time_reset:
            print('The time started again', flush=True)
            state['begin'] = None
        if state['begin'] is None:
            state['begin'], state['second'] = now, -1
        whole = math.floor(now)
        if whole != state['second']:
            # The first second is only part of one: not said.
            if state['second'] >= 0 and state['second'] >= state['begin']:
                print(f"Second {state['second']}: {state['cycles']} cycles, "
                      f"{time.monotonic() - state['wall']:.2f} s of wall time", flush=True)
            state.update(second=whole, cycles=0, wall=time.monotonic())
        state['cycles'] += 1
        time.sleep(work)
        if now - state['begin'] >= seconds:
            cycle.stop()

    report = component.run(step, hz=10.0)
    print(f'Stopped: {report.steps} steps, {report.skipped} skipped', flush=True)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'lockstep: {error}', file=sys.stderr)
        sys.exit(1)
