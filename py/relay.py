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

"""Reads and publishes in the same step: ``ros2 run crom_examples relay_py``.

Twice per second it reads /chatter and writes what it heard on /relay. It asks for data at
most 2.5 s old: start it with a talker, stop the talker, and the step stops running (the
cycles are held) until a talker is back. Ctrl-C ends it in order.

``crom ps`` shows what its cycles are doing while it runs. With a number of milliseconds as
argument, every step takes that long: ``relay_py 700`` is always late.
"""

import sys
import time

import crom

String = crom.message('example_interfaces/msg/String')


class Relay(crom.Component):

    def __init__(self, work):
        super().__init__('relay')
        self.work = work
        self.previous = 0
        self.chatter = self.connect_in(String, '/chatter')
        self.relayed = self.connect_out(String, '/relay')
        # The contract: the step only runs on data this recent.
        self.chatter.max_age = 2.5
        self.activity('relay', self.relay, hz=2.0, inputs=[self.chatter], outputs=[self.relayed])

    def relay(self, cycle):
        held = cycle.number - self.previous - 1
        self.previous = cycle.number
        if held > 0:
            print(f'Cycle {cycle.number}: fresh data after {held} held cycles', flush=True)
        news = self.chatter.updated()
        message = self.chatter.get()
        if message is not None:
            print(f"Cycle {cycle.number}: heard '{message.data}' ({'new' if news else 'again'})", flush=True)
            self.relayed.set(String(data=f'Relayed: {message.data}'))
        if self.work > 0:
            # A stretch with a name: ``crom trace`` shows it under ``/relay:work``.
            with cycle.span('work'):
                time.sleep(self.work)


if __name__ == '__main__':
    crom.init()
    # Pretended work per step, to see what a step that takes too long looks like.
    work = int(sys.argv[1]) / 1000.0 if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0.0
    report = crom.run(Relay(work)).activities[0]
    print(f'Stopped: {report.steps} steps, {report.held} held cycles, {report.deadline_misses} late', flush=True)
