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

"""One part of a robot whose modes are declared in ``modes.system.yaml``.

``ros2 run crom_examples rover_py lidar|camera|pilot|stopper``.

The lidar and the camera publish /scan and /image ten times per second. The pilot drives
(on /cmd_vel) at max_speed, a parameter; it needs a recent /scan (300 ms at most) and uses
the camera when there is one. The stopper holds the robot still. None of them knows about
modes: the daemon activates and deactivates them, and gives the pilot its speed, as the
mode says (crom mode load modes.system.yaml, then crom mode set degraded, crom mode, crom
mode log).
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    part = sys.argv[1] if len(sys.argv) > 1 else ''
    if part in ('lidar', 'camera'):
        topic = '/scan' if part == 'lidar' else '/image'
        sensor = crom.Component(part)
        out = sensor.connect_out(String, topic)
        print(f'The {part} publishes {topic}', flush=True)
        sensor.run(lambda cycle: out.set(String(data=f'{part} {cycle.number}')), hz=10.0)
    elif part == 'pilot':
        pilot = crom.Component('pilot')
        max_speed = pilot.param(
            'max_speed', 1.0, description='How fast to drive, in m/s', range=(0.0, 2.0))
        scan = pilot.connect(String, '/scan')
        # No step without a recent scan: driving blind is not an option.
        scan.max_age = 0.3
        image = pilot.connect(String, '/image')
        cmd = pilot.connect_out(String, '/cmd_vel')
        said = [None]

        def step(cycle):
            seeing = image.get_fresh(0.3) is not None
            now = (max_speed.get(), seeing)
            if said[0] != now:
                how = 'with the camera' if seeing else 'without the camera'
                print(f'Cycle {cycle.number}: driving at {now[0]:g} m/s, {how}', flush=True)
                said[0] = now
            cmd.set(String(data=f'drive {now[0]:g}'))

        pilot.run(step, hz=10.0, inputs=[scan, image])
    elif part == 'stopper':
        stopper = crom.Component('stopper')
        cmd = stopper.connect_out(String, '/cmd_vel')

        def hold(cycle):
            if cycle.number % 10 == 1:
                print(f'Cycle {cycle.number}: holding the robot still', flush=True)
            cmd.set(String(data='stop'))

        stopper.run(hold, hz=10.0)
    else:
        print('usage: rover_py lidar|camera|pilot|stopper', file=sys.stderr)
        sys.exit(2)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'rover: {error}', file=sys.stderr)
        sys.exit(1)
