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

"""A listener that only takes what was signed, in Python (D-110).

Reads example_interfaces/msg/String from /chatter with Options(integrity=True): what a
writer that signs publishes it hears; the rest it refuses as if it had not come, and CROM
says so.
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    component = crom.Component('guarded_listener')
    chatter = component.connect(String, '/chatter', crom.Options(integrity=True))
    rate = crom.Rate(100.0)
    while True:
        # Every writer of the topic is heard, even when several publish between two looks.
        for message, _info in chatter.drain():
            print(f'I heard: [{message.data}]', flush=True)
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        sys.exit(f'guarded_listener: {error}')
