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

"""The message types installed, and the text of one: ``ros2 run crom_examples type_info_py [TYPE]``.

It asks the core what is installed and the definition of a type as ROS 2 bags keep it
(D-125), with no package generated for it: what a recorder or a bridge needs.
"""

import sys

import crom


def main():
    ros_type = sys.argv[1] if len(sys.argv) > 1 else 'std_msgs/msg/Header'
    installed = crom.installed_types()
    print(f"{len(installed['interfaces'])} interfaces, {len(installed['types'])} types installed")
    print(crom.type_definition(ros_type), end='')


if __name__ == '__main__':
    try:
        main()
    except crom.Error as error:
        print(f'type_info: {error}', file=sys.stderr)
        sys.exit(1)
