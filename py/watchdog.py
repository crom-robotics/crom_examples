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

"""A watchdog on the deadline: ``ros2 run crom_examples watchdog_py``.

A controller at 50 Hz whose step must take less than 10 ms. From its cycle 20 on, one
step in two takes 15 ms, as on an overloaded machine. With nothing declared CROM only
says it, at most every ten seconds; this one stops after 3 misses in its last 5 cycles::

    watchdog_py         stops when it misses its deadline too often
    watchdog_py warn    only warns, and runs its 60 cycles
    watchdog_py stuck   its step 10 never ends: after 0.5 s the process ends with code 70
    watchdog_py daemon  no slow steps; it stops 2 s after the daemon of the domain is gone

The other reactions: ``'deactivate'`` (inactive until activated again, with
``crom lifecycle set``) and ``'fault'`` (the error processing of ROS 2). ``crom ps``
shows why a component was taken out. ``on_stale`` does the same for an input that keeps
being stale.

A step that never ends misses no deadline, since the deadline is checked when it ends: a
thread of CROM watches the steps instead. With nothing declared it says it after ten
times the deadline (at least one second) and ``crom ps`` shows it stuck;
``on_stuck=(seconds, 'exit')`` ends the process, for whoever supervises it to start it
again.

The modes, the restarts and the network are kept by the daemon (``cromd``): without it a
cycle goes on, and with nothing declared says it once, when the daemon has been gone for
3 s. ``on_daemon_lost`` reacts as the others do.
"""

import sys
import time

import crom


STUCK = sys.argv[1:2] == ['stuck']
SLOW = sys.argv[1:2] != ['daemon']


def step(cycle):
    # As a call that never returns.
    while STUCK and cycle.number == 10:
        time.sleep(1.0)
    if SLOW and cycle.number >= 20 and cycle.number % 2 == 0:
        time.sleep(0.015)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ''
    component = crom.Component('watchdog')
    report = component.run(
        step, hz=50.0, deadline=0.010, max_cycles=1500 if mode == 'daemon' else 60,
        on_miss=None if mode in ('warn', 'stuck', 'daemon') else ('stop', 3, 5),
        on_stuck=(0.5, 'exit') if mode == 'stuck' else None,
        on_daemon_lost=('stop', 2.0) if mode == 'daemon' else None)
    why = {
        crom.Stop.DEADLINE_MISSED: 'the deadline was missed too often',
        crom.Stop.DAEMON_LOST: 'the daemon of the domain was gone',
    }.get(report.stop, 'its cycles were done')
    print(f'Stopped: {why}, after {report.steps} steps ({report.deadline_misses} late)', flush=True)


if __name__ == '__main__':
    crom.init()
    main()
