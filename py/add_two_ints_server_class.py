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

"""The ROS 2 demo service server, as a CROM component written as a class.

``ros2 run crom_examples add_two_ints_server_class_py``

Answers /add_two_ints (example_interfaces/srv/AddTwoInts). Its activity has no clock: it
runs as soon as it is asked (D-161), and its thread sleeps in between.
"""

import crom

AddTwoInts = crom.service('example_interfaces/srv/AddTwoInts')


def wrapped(value):
    """The sum of two 64-bit numbers, as it is everywhere else."""
    return (value + 2**63) % 2**64 - 2**63


class Adder(crom.Component):

    def __init__(self):
        super().__init__('add_two_ints_server')
        self.service = self.serve(AddTwoInts, '/add_two_ints')
        self.activity('answer', self.answer, on_request=[self.service])
        self.info('Ready to add two ints')

    def answer(self, cycle):
        self.service.serve(self.add)

    def add(self, request):
        self.info(f'Incoming request a: {request.a} b: {request.b}')
        return AddTwoInts.Response(sum=wrapped(request.a + request.b))


def main():
    crom.run(Adder())


if __name__ == '__main__':
    crom.init()
    main()
