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

// One part of a chain whose order is in `ordered.system.yaml`, not in the code:
// `ros2 run crom_examples ordered_ts camera|smoother|pilot [cycles]`.
//
// The camera takes a reading (the instant it was taken), the smoother passes it on and the
// pilot says how old it is. Each is a plain component at 10 Hz; `crom schedule set
// ordered.system.yaml` puts them one after the other in each period, whatever their
// language, and the pilot then always works on a reading of the same period.

import { Component, init, type RunOptions } from '@crom/node';

async function main(): Promise<void> {
  const role = process.argv[2] ?? '';
  const cycles = process.argv.slice(3).map(Number).find((n) => Number.isInteger(n) && n > 0);
  // Each stage may take 20 ms (what the order adds up to place them), and its step takes at
  // most 5 ms. Node is never real time: the budget is a note, not a guarantee.
  const schedule: RunOptions = { hz: 10, deadline: 0.02, budget: 0.005, ...(cycles ? { maxCycles: cycles } : {}) };
  if (role === 'camera') {
    const camera = new Component('camera');
    const raw = camera.connectOut('/raw', 'example_interfaces/msg/String');
    // A reading is the instant it was taken.
    await camera.run(schedule, (cycle) => raw.set({ data: String(cycle.nowNs) }));
  } else if (role === 'smoother') {
    const smoother = new Component('smoother');
    const raw = smoother.connectIn('/raw', 'example_interfaces/msg/String');
    const smooth = smoother.connectOut('/smooth', 'example_interfaces/msg/String');
    await smoother.run({ ...schedule, inputs: [raw] }, () => {
      const reading = raw.get();
      if (reading !== undefined) smooth.set(reading);
    });
  } else if (role === 'pilot') {
    const pilot = new Component('pilot');
    const smooth = pilot.connectIn('/smooth', 'example_interfaces/msg/String');
    await pilot.run({ ...schedule, inputs: [smooth] }, (cycle) => {
      const reading = smooth.get();
      if (reading !== undefined) {
        const age = (cycle.nowNs - BigInt(reading.data)) / 1_000_000n;
        console.log(`Cycle ${cycle.number}: the pilot works on a reading ${age} ms old`);
      }
    });
  } else {
    console.error('usage: ordered_ts camera|smoother|pilot [cycles]');
    process.exitCode = 2;
  }
}

init();
main();
