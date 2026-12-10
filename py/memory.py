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

"""How much memory a topic takes, and how it grows, in Python.

Once per second publishes a longer note on two topics. /notes is elastic, the default: it
starts small and its memory grows when a note does not fit, with nothing lost.
/notes_fixed is declared fixed with 2 KiB, as real time needs: its memory never grows,
and a note that does not fit is refused. `crom topic info /notes` says how often it grew.
"""

import sys

import crom


def main():
    String = crom.message('example_interfaces/msg/String')
    component = crom.Component('memory')
    notes = component.connect_out(String, '/notes')
    fixed = component.connect_out(String, '/notes_fixed', crom.Options(capacity=2048, fixed=True))
    rate = crom.Rate(1.0)
    count = 0
    while True:
        count += 1
        note = String(data=f'note {count}: ' + 'x' * (1500 * count))
        notes.set(note)
        print(f'A note of {len(note.data)} characters: /notes has room for {notes.capacity} bytes',
              flush=True)
        try:
            fixed.set(note)
            print('  /notes_fixed took it too', flush=True)
        except crom.Error as error:
            if error.status != crom.Status.TOO_LARGE:
                raise
            print(f'  /notes_fixed refused it: it never grows past {fixed.capacity} bytes', flush=True)
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except crom.Error as error:
        sys.exit(f'memory: {error}')
