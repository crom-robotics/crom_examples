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

"""One stage of a pipeline ordered by the system file: ``ordered_py camera|smoother|pilot [cycles]``.

The camera stamps a reading, the smoother passes it on and the pilot says how old it is.
Each is a plain component in a process of its own, at 10 Hz. Run alone, they wake when they
happen to: the pilot works on readings of any age up to two periods. With the order of
``ordered.system.yaml`` in the domain (``crom schedule set ordered.system.yaml``), each runs
in its place of the period of the machine, and the pilot works on the reading of that same
period, always as old as the deadlines before it (40 ms here). No code changes.
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    role = sys.argv[1] if len(sys.argv) > 1 else ''
    numbers = [int(a) for a in sys.argv[2:] if a.isdigit() and int(a) > 0]
    # Each stage may take 20 ms (what the order adds up to place them), and its step takes at
    # most 5 ms. Python is never real time: the budget is a note, not a guarantee.
    schedule = {'hz': 10.0, 'deadline': 0.02, 'budget': 0.005, 'max_cycles': numbers[0] if numbers else None}

    if role == 'camera':
        camera = crom.Component('camera')
        raw = camera.connect_out(String, '/raw')

        # A reading is the instant it was taken.
        def take(cycle):
            raw.set(String(data=str(cycle.now.nanoseconds)))

        camera.run(take, **schedule)
    elif role == 'smoother':
        smoother = crom.Component('smoother')
        raw = smoother.connect(String, '/raw')
        smooth = smoother.connect_out(String, '/smooth')

        def pass_on(_cycle):
            reading = raw.get()
            if reading is not None:
                smooth.set(reading)

        smoother.run(pass_on, inputs=[raw], **schedule)
    elif role == 'pilot':
        pilot = crom.Component('pilot')
        smooth = pilot.connect(String, '/smooth')

        def drive(cycle):
            reading = smooth.get()
            if reading is not None:
                age = (cycle.now.nanoseconds - int(reading.data)) // 1_000_000
                print(f'Cycle {cycle.number}: the pilot works on a reading {age} ms old', flush=True)

        pilot.run(drive, inputs=[smooth], **schedule)
    else:
        print('usage: ordered_py camera|smoother|pilot [cycles]', file=sys.stderr)
        sys.exit(2)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'ordered: {error}', file=sys.stderr)
        sys.exit(1)
