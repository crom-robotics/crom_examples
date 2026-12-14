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
"""A camera, in Python: ``ros2 run crom_examples camera_py``.

Ten times per second publishes a 640x480 color image (900 KiB) on /image. A message this
large is declared: the capacity of the topic is the image and its header, and it is fixed,
so that its memory is taken once, at the start, and never grows.

    camera_py          until Ctrl-C
    camera_py 30       stop after 30 frames
"""

import sys

import crom

Image = crom.message('sensor_msgs/msg/Image')
WIDTH, HEIGHT = 640, 480


def main():
    frames = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    component = crom.Component('camera')
    pixels = WIDTH * HEIGHT * 3
    # The pixels and some room for the header.
    image_out = component.connect_out(Image, '/image', crom.Options(capacity=pixels + 1024, fixed=True))
    # One row of colors; each frame shifts it a little.
    row = bytes(x & 0xFF for x in range(WIDTH) for _ in range(3))
    rate = crom.Rate(10.0)
    n = 0
    while frames == 0 or n < frames:
        n += 1
        shift = (n * 4 % WIDTH) * 3
        moved = row[shift:] + row[:shift]
        image = Image(width=WIDTH, height=HEIGHT, encoding='rgb8', step=WIDTH * 3, data=moved * HEIGHT)
        image.header.frame_id = 'camera'
        image.header.stamp = component.now().to_msg()
        image_out.set(image)
        if n % 10 == 0:
            print(f'Frame {n}: {WIDTH}x{HEIGHT} rgb8, {pixels} bytes', flush=True)
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        print(f'camera: {error}', file=sys.stderr)
        sys.exit(1)
