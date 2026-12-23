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
"""What the system costs, look after look (D-154).

Each machine, its CROM processes and their cycles, as ``crom usage --json`` says it. A tool
that draws charts (Crom Manager's Dashboard) reads this; here each look is printed as JSON:

    ros2 run crom_examples rover lidar &
    ros2 run crom_examples usage_watch_py 3

Rates need two looks: the first says ``null`` for them, never zero.
"""

import json
import sys
import time

import crom


def main():
    try:
        looks = int(sys.argv[1]) if len(sys.argv) > 1 else 3
    except ValueError:
        looks = 0
    if looks <= 0 or len(sys.argv) > 2:
        print('usage: usage_watch_py [looks]', file=sys.stderr)
        return 2
    try:
        # A watch of the domain of the environment: no component of its own.
        watch = crom.system_watch()
        for look in range(looks):
            if look > 0:
                time.sleep(1.0)
            print(json.dumps(watch.usage(), separators=(',', ':')), flush=True)
    except crom.Error as e:
        print(f'usage_watch: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    crom.init()
    sys.exit(main())
