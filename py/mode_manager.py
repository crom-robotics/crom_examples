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

"""A program that manages the modes of the system (D-105).

``ros2 run crom_examples mode_manager_py``, beside the rover of ``modes.system.yaml``.

The rules of the system only go down: without the lidar, the robot stops in safe_stop and
stays there. This component brings it back: it reads the mode on /crom/mode and, while it
is safe_stop, asks for nominal every 3 s and says how it went. Asking never waits, inside
the step too; the outcome comes in a later step.
"""

import sys

import crom


def main():
    String = crom.message('std_msgs/msg/String')
    component = crom.Component('mode_manager')
    # Made before it runs: it has a thread of its own, which sends what the step asks.
    modes = component.modes()
    mode = component.connect(String, '/crom/mode')
    state = {'asked': None, 'since': 0}
    print('Watching the mode of the system', flush=True)

    def step(cycle):
        said = mode.get()
        now = said.data if said is not None else ''
        state['since'] += 1
        if state['asked'] is not None:
            outcome = state['asked'].outcome()
            if outcome is not None:
                if outcome.reached:
                    print(f'Cycle {cycle.number}: back in nominal', flush=True)
                else:
                    print(f'Cycle {cycle.number}: not yet, in {outcome.now or ""} ({outcome.why})', flush=True)
                state['asked'] = None
        elif now == 'safe_stop' and state['since'] >= 3:
            print(f'Cycle {cycle.number}: in safe_stop, trying nominal', flush=True)
            # Why, for `crom mode log`.
            state['asked'] = modes.set('nominal', 'three cycles in safe_stop')
            state['since'] = 0

    component.run(step, hz=1.0, inputs=[mode])


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'mode_manager: {error}', file=sys.stderr)
        sys.exit(1)
