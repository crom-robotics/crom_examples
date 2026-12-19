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

"""A relay of bytes: ``ros2 run crom_examples raw_relay_py /chatter example_interfaces/msg/String``.

It reads a topic by the name of its type, its messages as CDR bytes (D-94, D-125), and
publishes them as they came on ``<topic>_raw``: what a bridge or a recorder does, for any type
installed, without a class for it. Start ``talker`` first.
"""

import sys

import crom


def main(topic, type_name):
    me = crom.Component('raw_relay')
    source = me.connect_generic(topic, type_name)
    sink = me.connect_out_generic(topic + '_raw', type_name)
    relayed = 0
    while relayed < 10:
        if not source.wait(1.0):
            continue
        for data, _info in source.drain():
            sink.set(data)
            relayed += 1
            print(f'Relayed {len(data)} bytes of {type_name}', flush=True)


if __name__ == '__main__':
    topic = sys.argv[1] if len(sys.argv) > 1 else '/chatter'
    type_name = sys.argv[2] if len(sys.argv) > 2 else 'example_interfaces/msg/String'
    try:
        main(topic, type_name)
    except crom.Error as error:
        print(f'raw_relay: {error}', file=sys.stderr)
        sys.exit(1)
