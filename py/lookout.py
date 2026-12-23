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

"""A component that keeps an eye on the domain from its step: ``ros2 run crom_examples lookout_py``.

Looking at a domain may take a while (the other machines are asked too), and a step never
waits. So a step asks for the view once a second, and a later one takes it when it came::

    50 Hz:   ask what ``crom topic list`` says, or take the answer; say what changed

    lookout_py          until Ctrl-C
    lookout_py 200      stop after 200 cycles

Start and stop ``talker`` meanwhile.
"""

import sys

import crom


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    me = crom.Component('lookout')
    manager = me.manager()
    asked, seen = None, set()

    def step(cycle):
        nonlocal asked, seen
        if asked is None and cycle.number % 50 == 1:
            asked = manager.system_view('topic list')
        # Nothing yet: a later step looks again.
        outcome = asked.outcome() if asked is not None else None
        if outcome is None:
            return
        asked = None
        if not outcome.done:
            print(f'not seen: {outcome.why}', flush=True)
            return
        topics = {topic['name'] for topic in outcome.told['topics']}
        for topic in sorted(topics - seen):
            print(f'new topic {topic}', flush=True)
        for topic in sorted(seen - topics):
            print(f'no more {topic}', flush=True)
        seen = topics

    me.run(step, hz=50.0, max_cycles=numbers[0] if numbers else None)


if __name__ == '__main__':
    crom.init()
    main()
