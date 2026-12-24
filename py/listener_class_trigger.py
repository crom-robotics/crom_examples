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

"""The ROS 2 demo listener, as a CROM component written as a class, woken by its data.

Reads example_interfaces/msg/String from /chatter_1 and /chatter_2, whoever writes them:
other CROM components through shared memory, or ROS 2 nodes through cromd. Its activity
has no clock: it runs as soon as a message comes on either topic (D-156, D-161), and its
thread sleeps in between.

    listener_class_trigger_py        until Ctrl-C
    listener_class_trigger_py 4      stop after 4 runs
"""

import sys

import crom

String = crom.message('example_interfaces/msg/String')


class Listener(crom.Component):

    def __init__(self, runs=None):
        super().__init__('listener')
        self.chatter_1 = self.connect_in(String, '/chatter_1')
        self.chatter_2 = self.connect_in(String, '/chatter_2')
        self.activity('listen', self.listen, on_new_data=[self.chatter_1, self.chatter_2], max_cycles=runs)

    # Every message that came on both topics since its last run.
    def listen(self, cycle):
        for topic, chatter in (('/chatter_1', self.chatter_1), ('/chatter_2', self.chatter_2)):
            for message, _info in chatter.drain():
                print(f'I heard on {topic}: [{message.data}]', flush=True)


def main():
    runs = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() and int(sys.argv[1]) > 0 else None
    print(crom.run(Listener(runs)), flush=True)


if __name__ == '__main__':
    crom.init()
    main()
