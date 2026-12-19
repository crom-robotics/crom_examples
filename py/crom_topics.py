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

"""`crom topic list`, written as an extension of crom (D-125): ``crom topics [-t]``.

Installed as ``crom-topics``, it makes ``crom topics``. It is the command of ``crom`` written
again by someone who has only the public API: it asks the core what ``crom topic list --json``
says, without being a component, and prints it as ``crom topic list`` does. The tests of
crom_examples compare the two: if one day it cannot be written this way, they say so.
"""

import sys

import crom


def main():
    if '--help' in sys.argv[1:]:
        print('The topics of the domain, as crom topic list says them (an extension, D-125)')
        return 0
    with_types = '-t' in sys.argv[1:]
    for topic in crom.system_view('topic list')['topics']:
        print(f"{topic['name']} [{', '.join(topic['types'])}]" if with_types else topic['name'])
    return 0


if __name__ == '__main__':
    crom.init()
    sys.exit(main())
