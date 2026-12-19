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
"""A supervisor of other components: `ros2 run crom_examples supervisor_py`.

It looks at `relay` without touching it: its life cycle and its cycles (what `crom ps`
shows) and the rate of its topic `/relay`, measured without subscribing (what `crom top`
shows). Then it takes it out of work and back, asking without waiting and following how it
went (what `crom lifecycle set` does). Start `talker` and `relay` first.
"""

import sys
import time

import crom


def said(asked):
    return 'done' if asked.done else f'not done ({asked.why})'


def main():
    me = crom.Component('supervisor')
    # Until relay runs.
    deadline = time.monotonic() + 10
    while True:
        try:
            seen = me.observe('/relay')
            if seen.state == 'active':
                break
        except crom.Error:
            pass
        if time.monotonic() > deadline:
            print('supervisor: /relay is not running (start talker and relay first)', file=sys.stderr)
            return 1
        time.sleep(0.1)
    hz = 1 / seen.cycles[0].period if seen.cycles else 0.0
    print(f'/relay: active, {len(seen.cycles)} cycle(s), the first at {hz:.1f} Hz', flush=True)
    # Its topic, between two looks.
    watch = me.topic_watch('/relay')
    watch.look()
    time.sleep(2)
    topic = watch.look()
    print(f'/relay (topic): {topic.writers} writer(s), {topic.hz or 0.0:.1f} per second', flush=True)
    # Out of work and back, without waiting; here there is nothing else to do: it waits.
    manager = me.manager()
    print('deactivate:', said(manager.transition('/relay', 'deactivate').wait(5.0)), flush=True)
    print('/relay:', me.observe('/relay').state, flush=True)
    print('activate:', said(manager.transition('/relay', 'activate').wait(5.0)), flush=True)
    return 0


if __name__ == '__main__':
    crom.init()
    sys.exit(main())
