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
"""A switchboard: points a port of a running component at one topic after another.

From outside, as a GUI that rewires a system would (or `crom remap`):

    ros2 run crom_examples listener_py &
    ros2 run crom_examples talker_py --ros-args -r chatter:=/chatter2 &
    ros2 run crom_examples switchboard_py /listener /chatter /chatter2 /chatter

The listener hears the talker only while its input points at /chatter2. At the end,
every port of the component goes back where it was declared.
"""

import sys
import time

import crom
import crom.remote


def main():
    if len(sys.argv) < 4:
        print('usage: switchboard_py <component> <port> <topic>...', file=sys.stderr)
        return 2
    node, port, topics = sys.argv[1], sys.argv[2], sys.argv[3:]
    try:
        for component in crom.remote.ports():
            if component.node == node:
                for p in component.ports:
                    print(f'{node}: {p.kind} {p.declared} -> {p.current}', flush=True)
        # The whole plan checked first, where the component runs: nothing changes if any of
        # it could not be done.
        for topic in topics:
            crom.remote.check(node, {port: topic})
        for topic in topics:
            # All or nothing, and done between two cycles of the component.
            for done in crom.remote.remap(node, {port: topic}):
                print(f'{node}: {done.port} {done.before} -> {done.now}', flush=True)
            time.sleep(1.0)
        for done in crom.remote.reset(node):
            print(f'{node}: {done.port} back to {done.now}', flush=True)
    except crom.Error as e:
        print(f'switchboard: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    crom.init()
    sys.exit(main())
