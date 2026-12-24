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
"""A console: what a tool that manages a system does, without being a component itself.

Crom Manager does it in a browser. It says every parameter of a component with its value,
takes it through a transition if asked, and says what the audit trail wrote: the change, in
the name of whoever the console acts for (CROM_ACTOR):

    ros2 run crom_examples run_reconfigure &
    CROM_ACTOR=console:alice ros2 run crom_examples console_py /robot deactivate

Each answer is printed as JSON, as a console passes it to its page.
"""

import json
import sys

import crom


def main():
    if len(sys.argv) not in (2, 3):
        print('usage: console_py <component> [configure|activate|deactivate|cleanup|shutdown]', file=sys.stderr)
        return 2
    node = sys.argv[1]
    try:
        # The domain of the environment, asked as this program: no component of its own.
        manager = crom.system_manager(timeout=5.0)
        described = manager.system_view('param describe', node).wait(10.0)
        if not described.done:
            raise crom.Error(crom.Status.ARGUMENT, described.why)
        print(json.dumps(described.told, separators=(',', ':')), flush=True)
        if len(sys.argv) == 3:
            name = sys.argv[2]
            outcome = manager.transition(node, name).wait(10.0)
            print(f'{node} {name}: ' + ('done' if outcome.done else f'not done ({outcome.why})'), flush=True)
        # Who changed what in the last minute, this console among them.
        print(json.dumps(crom.system_view('audit', '1min'), separators=(',', ':')), flush=True)
    except crom.Error as e:
        print(f'console: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    crom.init()
    sys.exit(main())
