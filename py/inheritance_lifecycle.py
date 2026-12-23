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

"""A component written as a class with code for its life cycle (D-157):
``ros2 run crom_examples inheritance_lifecycle_py``.

The same as inheritance_py, and ``on_transition`` starts x again from 0.0 each time the
component becomes active. It starts active; to see it again:

    crom lifecycle set /my_crom_node deactivate
    crom lifecycle set /my_crom_node activate

    inheritance_lifecycle_py          until Ctrl-C
    inheritance_lifecycle_py 50       stop after 50 cycles
"""

import sys

import crom


class MyCromNode(crom.Component):

    def __init__(self):
        super().__init__('my_crom_node')
        self.x = 1.0

    def step(self, cycle):
        self.x += 1.0
        if cycle.number % 10 == 0:
            self.info(f'cycle {cycle.number}, x = {self.x}')

    def on_transition(self, transition):
        if transition == 'activate':
            self.x = 0.0
            self.info('active: x = 0.0')
        return True


def main():
    cycles = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else None
    node = MyCromNode()
    print(node.run(hz=10.0, max_cycles=cycles), flush=True)


if __name__ == '__main__':
    crom.init()
    main()
