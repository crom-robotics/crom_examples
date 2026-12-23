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

"""A component written as a class whose activities are its own methods:
``ros2 run crom_examples inheritance_activities_py``.

Like inheritance_py, with two activities instead of one step, each in a thread CROM makes:

    count,  10 Hz:   adds 1 to x
    report,  1 Hz:   says x

One life cycle for both: ``crom lifecycle set /my_crom_node deactivate`` stops them.

    inheritance_activities_py        until Ctrl-C
    inheritance_activities_py 5      stop after 5 reports

``crom ps`` shows ``/my_crom_node``, ``/my_crom_node:count`` and ``/my_crom_node:report``.
"""

import sys

import crom


class MyCromNode(crom.Component):

    def __init__(self, reports=None):
        super().__init__('my_crom_node')
        self.x = 1.0
        self._reports = reports
        # The step of each activity is a method of this object.
        self.activities = [
            self.activity('count', self.count, hz=10.0),
            self.activity('report', self.report, hz=1.0),
        ]

    def count(self, cycle):
        self.x += 1.0

    def report(self, cycle):
        self.info(f'report {cycle.number}, x = {self.x}')
        if self._reports is not None and cycle.number >= self._reports:
            cycle.stop()


def main():
    reports = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else None
    node = MyCromNode(reports)
    print(crom.run(node, node.activities), flush=True)


if __name__ == '__main__':
    crom.init()
    main()
