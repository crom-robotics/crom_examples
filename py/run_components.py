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

"""Several components in one process, run together: ``ros2 run crom_examples run_components_py``.

A camera grabs ten images per second and a detector looks at each one as it comes: two
components, each with its activity, given to one ``crom.run``. Each keeps its own life
cycle (``crom lifecycle set /detector deactivate`` stops only the detector), and the run
ends when one of them ends.

    run_components_py        until Ctrl-C
    run_components_py 20     stop after 20 images
"""

import sys

import crom

String = crom.message('example_interfaces/msg/String')


class Camera(crom.Component):

    def __init__(self, images=None):
        super().__init__('camera')
        self.images = self.connect_out(String, '/images')
        self.activity('grab', self.grab, hz=10.0, max_cycles=images)

    def grab(self, cycle):
        self.images.set(String(data=f'image {cycle.number}'))


class Detector(crom.Component):

    def __init__(self):
        super().__init__('detector')
        self.images = self.connect_in(String, '/images')
        self.activity('detect', self.detect, on_new_data=[self.images])

    def detect(self, cycle):
        for image, _info in self.images.drain():
            print(f'Detector: looked at {image.data}', flush=True)


if __name__ == '__main__':
    crom.init()
    images = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() and int(sys.argv[1]) > 0 else None
    reports = crom.run(Camera(images), Detector())
    print(f'Stopped: {reports.activities[0].steps} images, {reports.activities[1].steps} looks', flush=True)
