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

"""The ROS 2 demo listener, in CROM: ``ros2 run crom_examples listener_py``.

Like a callback of ROS 2, its code runs only when a message comes on /chatter, and the rest
of the time its thread sleeps; but it is a step of CROM: it sees every message that came
since its last run, with nothing else running in it, and ``crom ps`` shows its runs.
"""

import crom

String = crom.message('example_interfaces/msg/String')


class Listener(crom.Component):

    def __init__(self):
        super().__init__('listener')
        self.chatter = self.connect_in(String, '/chatter')
        # No clock: it runs when /chatter has new data.
        self.activity('listen', self.listen, on_new_data=[self.chatter])

    def listen(self, cycle):
        for message, _info in self.chatter.drain():
            print(f'I heard: [{message.data}]', flush=True)


if __name__ == '__main__':
    crom.init()
    crom.run(Listener())
