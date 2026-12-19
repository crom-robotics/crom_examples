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

"""A dead man's handle, in Python (Aud-8): ``deadman_py teleop [orders]`` or ``deadman_py driver``.

The teleop publishes an order on /cmd ten times per second, each good for 0.3 s after it is
published (Options(valid_for=0.3)); after ``orders`` of them (default 30) it goes silent, as
a teleop whose operator let go, but it does not leave. The driver reads /cmd ten times per
second and declares nothing: past its 0.3 s the last order is as none, and it stops.
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    role = sys.argv[1] if len(sys.argv) > 1 else ''
    rate = crom.Rate(10.0)
    if role == 'teleop':
        orders = int(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2].isdigit() else 30
        component = crom.Component('teleop')
        cmd = component.connect_out(String, '/cmd', crom.Options(valid_for=0.3))
        sent = 0
        while crom.ok():
            if sent < orders:
                cmd.set(String(data='forward 0.5'))
                sent += 1
                if sent == orders:
                    print(f'Teleop: the operator let go after {sent} orders', flush=True)
            rate.sleep()
    elif role == 'driver':
        component = crom.Component('driver')
        cmd = component.connect_in(String, '/cmd')
        while crom.ok():
            order = cmd.get()
            print(f'Driver: {order.data}' if order is not None else 'Driver: no valid order, stopped', flush=True)
            rate.sleep()
    else:
        print('usage: deadman_py teleop [orders] | deadman_py driver', file=sys.stderr)
        sys.exit(2)


if __name__ == '__main__':
    crom.init()
    main()
