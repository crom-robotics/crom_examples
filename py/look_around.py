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

"""What a tool outside CROM sees of a domain: ``ros2 run crom_examples look_around_py``.

It asks the core what ``crom topic list`` and ``crom ps`` say (D-125), as their ``--json``
says it, and tells the topics with their types and the components with their place. Start
``talker`` first.
"""

import sys

import crom


def main():
    me = crom.Component('look_around')
    for topic in me.system_view('topic list')['topics']:
        print(f"topic {topic['name']} [{', '.join(topic['types'])}]")
    for node in me.system_view('ps')['nodes']:
        print(f"component {node['node']} ({node['where']})")


if __name__ == '__main__':
    try:
        main()
    except crom.Error as error:
        print(f'look_around: {error}', file=sys.stderr)
        sys.exit(1)
