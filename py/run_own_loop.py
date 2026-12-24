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

"""The program's own loop, without a schedule of CROM: ``ros2 run crom_examples run_own_loop_py``.

For a program that has a loop of its own: it waits for /chatter (``wait`` sleeps until
something comes, with no rate to choose) and drains what came. CROM does not schedule it:
no deadline, no life cycle, nothing in ``crom ps`` but its ports. The preferred way is an
activity on its data and ``crom.run`` (listener_py).

    run_own_loop_py        until Ctrl-C
    run_own_loop_py 5      stop after 5 messages
"""

import sys

import crom

String = crom.message('example_interfaces/msg/String')

if __name__ == '__main__':
    crom.init()
    component = crom.Component('own_loop')
    chatter = component.connect_in(String, '/chatter')
    most = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    heard = 0
    while crom.ok() and (most == 0 or heard < most):
        if chatter.wait(1.0):
            for message, _info in chatter.drain():
                print(f'I heard: [{message.data}]', flush=True)
                heard += 1
