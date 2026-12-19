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

"""The clock of the domain from a program: ``ros2 run crom_examples clock_pin_py [PIN]``.

It pins the clock as ``crom clock pin`` does (``system`` by default; ``sim``, ``gazebo
[<world>]``), says what it is pinned to, and takes the pin away (D-125). A pin lasts while
the daemon of the domain lives: start ``talker`` first.
"""

import sys

import crom


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else 'system'
    crom.clock.pin(which)
    print(f'pinned to {crom.clock.pinned()}')
    crom.clock.unpin()
    print(f'unpinned: {crom.clock.pinned()}')


if __name__ == '__main__':
    try:
        main()
    except crom.Error as error:
        print(f'clock_pin: {error}', file=sys.stderr)
        sys.exit(1)
