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

"""A stage that runs as soon as data comes, also between the cycles of its loop (CROM D-156).

A lidar (a thread here) publishes /scan every 130 ms, out of step with a sequence of 5 Hz. The
perception runs on a trigger by data on /scan: the sequence wakes up for it as soon as a scan
is published, instead of at its next cycle up to 200 ms later. Each line says how long after
its publication the perception saw the scan::

    5 Hz (a sequence):   perception (on the data of /scan, at most 20 Hz for data)

    ros2 run crom_examples on_data_py          until Ctrl-C
    ros2 run crom_examples on_data_py 10       stop after 10 cycles of the sequence
"""

import sys
import threading
import time

import crom

String = crom.message('example_interfaces/msg/String')


def main():
    cycles = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else None
    start = time.monotonic_ns()
    # The lidar: each scan says when it was published, in microseconds since the start.
    lidar = crom.Component('lidar')
    scans = lidar.connect_out(String, '/scan')
    done = threading.Event()

    def publish():
        while not done.wait(0.13):
            scans.set(String(data=str((time.monotonic_ns() - start) // 1000)))

    publisher = threading.Thread(target=publish, daemon=True)
    publisher.start()

    perception = crom.Component('perception')
    scan = perception.connect_in(String, '/scan')
    sequence = crom.Sequence()
    data = sequence.trigger_on('scans', ['/scan'])

    def perceive(cycle):
        if data.has_new('/scan'):
            message = scan.get()
            if message is not None:
                late = (time.monotonic_ns() - start) // 1000 - int(message.data)
                print(f'Scan seen {late / 1000:.1f} ms after it was published', flush=True)

    sequence.add(perception, perceive, inputs=[scan], on=[data], at_most=20.0)
    whole, stages = sequence.run(hz=5.0, max_cycles=cycles)
    done.set()
    print(f'Stopped: {whole.steps} cycles of the sequence, {stages[0].steps} runs of the perception')


if __name__ == '__main__':
    crom.init()
    main()
