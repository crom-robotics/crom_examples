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

"""Code that runs when a message comes on either of two topics.

``ros2 run crom_examples on_messages_py``

Like two callbacks of ROS 2, but one step of CROM: it runs as soon as /left or /right has
new data, and sees what came on each since its last run. The two never run at the same
time, so what they share needs no lock.

    on_messages_py        until Ctrl-C
    on_messages_py 4      stop after 4 runs
"""

import sys

import crom

String = crom.message('example_interfaces/msg/String')


class Listener(crom.Component):

    def __init__(self, runs=None):
        super().__init__('on_messages')
        self.count = 0
        self.left = self.connect_in(String, '/left')
        self.right = self.connect_in(String, '/right')
        self.activity('listen', self.listen, on_new_data=[self.left, self.right], max_cycles=runs)

    def listen(self, cycle):
        # Only the one that has news gives something.
        for topic, chatter in (('/left', self.left), ('/right', self.right)):
            for message, _info in chatter.drain():
                self.count += 1
                print(f'I heard on {topic}: [{message.data}] ({self.count} so far)', flush=True)


if __name__ == '__main__':
    crom.init()
    runs = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() and int(sys.argv[1]) > 0 else None
    crom.run(Listener(runs))
