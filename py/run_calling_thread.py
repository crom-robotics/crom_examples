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

"""One activity in the main thread, another in a thread of CROM.

``ros2 run crom_examples run_calling_thread_py``

A viewer whose drawing must happen in the main thread (as a graphics toolkit asks) and a
recorder that runs in a thread of CROM: ``in_calling_thread`` keeps ``draw`` in the thread
that calls ``crom.run()``, which also makes the transitions between its steps (D-161).

    run_calling_thread_py        until Ctrl-C
    run_calling_thread_py 20     stop after 20 drawings
"""

import sys
import threading

import crom


class Viewer(crom.Component):

    def __init__(self, drawings=None):
        super().__init__('viewer')
        self.drawings = drawings
        self.recorded = 0
        self.activity('draw', self.draw, hz=30.0, in_calling_thread=True)
        self.activity('record', self.record, hz=5.0)

    def draw(self, cycle):
        if cycle.number % 10 == 0:
            where = 'the main thread' if threading.current_thread() is threading.main_thread() else 'another thread'
            print(f'Draw {cycle.number} in {where}', flush=True)
        if self.drawings is not None and cycle.number >= self.drawings:
            cycle.stop()

    def record(self, cycle):
        self.recorded += 1
        where = 'the main thread' if threading.current_thread() is threading.main_thread() else 'a thread of CROM'
        print(f'Record {self.recorded} in {where}', flush=True)


def main():
    drawings = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() and int(sys.argv[1]) > 0 else None
    print(crom.run(Viewer(drawings)), flush=True)


if __name__ == '__main__':
    crom.init()
    main()
