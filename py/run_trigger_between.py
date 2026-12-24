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

"""Two activities of one component, the second woken by the first.

``ros2 run crom_examples run_trigger_between_py``

A planner plans every 100 ms and, every second plan, raises a trigger of its component;
the follower has no clock: it runs as soon as the trigger is raised (D-161), in its own
thread, which sleeps in between.

    run_trigger_between_py        until Ctrl-C
    run_trigger_between_py 10     stop after 10 plans
"""

import sys

import crom


class Planner(crom.Component):

    def __init__(self, plans=None):
        super().__init__('planner')
        self.plans = plans
        self.followed = 0
        self.path_ready = self.trigger('path_ready')
        self.activity('plan', self.plan, hz=10.0, raises=[self.path_ready])
        self.activity('follow', self.follow, on=[self.path_ready])

    def plan(self, cycle):
        if cycle.number % 2 == 0:
            print(f'Plan {cycle.number}: a new path', flush=True)
            self.path_ready.raise_()
        if self.plans is not None and cycle.number >= self.plans:
            cycle.stop()

    def follow(self, cycle):
        self.followed += 1
        print(f'Follow: path {self.followed}', flush=True)


def main():
    plans = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() and int(sys.argv[1]) > 0 else None
    print(crom.run(Planner(plans)), flush=True)


if __name__ == '__main__':
    crom.init()
    main()
