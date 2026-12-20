#!/usr/bin/env node
// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// A watchdog on the deadline: `ros2 run crom_examples watchdog_ts`.
//
// A controller at 50 Hz whose step must take less than 10 ms. From its cycle 20 on, one step
// in two takes 15 ms, as on an overloaded machine. With nothing declared CROM only says it,
// at most every ten seconds; this one stops after 3 misses in its last 5 cycles:
//
//     watchdog_ts         stops when it misses its deadline too often
//     watchdog_ts warn    only warns, and runs its 60 cycles
//     watchdog_ts stuck   its step 10 never ends: after 0.5 s the process ends with code 70
//     watchdog_ts daemon  no slow steps; it stops 2 s after the daemon of the domain is gone
//
// A step that never ends misses no deadline, since the deadline is checked when it ends: a
// thread of CROM watches the steps instead. The other reactions are 'deactivate' and
// 'fault'; onStale does the same for an input that keeps being stale.

import { Component, init } from '@crom/node';
import type { RunOptions } from '@crom/node';

// A step that takes `ms` milliseconds, as a call that blocks.
function busy(ms: number): void {
  Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);
}

async function main(): Promise<void> {
  const mode = process.argv[2] ?? '';
  const stuck = mode === 'stuck';
  const slow = mode !== 'daemon';
  const component = new Component('watchdog');
  const options: RunOptions = { hz: 50, deadline: 0.01, maxCycles: mode === 'daemon' ? 1500 : 60 };
  if (!['warn', 'stuck', 'daemon'].includes(mode)) options.onMiss = ['stop', 3, 5];
  if (stuck) options.onStuck = [0.5, 'exit'];
  if (mode === 'daemon') options.onDaemonLost = ['stop', 2];
  const report = await component.run(options, (cycle) => {
    // As a call that never returns.
    while (stuck && cycle.number === 10) busy(1000);
    if (slow && cycle.number >= 20 && cycle.number % 2 === 0) busy(15);
  });
  const why: Record<string, string> = {
    deadline_missed: 'the deadline was missed too often',
    daemon_lost: 'the daemon of the domain was gone',
  };
  console.log(
    `Stopped: ${why[report.stop] ?? 'its cycles were done'}, after ${report.steps} steps (${report.deadlineMisses} late)`,
  );
}

init();
main();
