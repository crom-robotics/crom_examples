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

// A component that hands its loop to CROM: `ros2 run crom_examples relay_ts`.
//
// Twice per second it reads /chatter and writes what it heard on /relay. It asks for data at
// most 2.5 s old: start it with a talker, stop the talker, and the step stops running (the
// cycles are held) until a talker is back. Ctrl-C ends it in order.
//
// `crom ps` shows what its cycles are doing while it runs. With a number of milliseconds as
// argument, every step takes that long: `relay_ts 700` is always late.

import { Component, init } from '@crom/node';

// Pretended work: the step holds the thread of Node, as a long computation would.
function busy(ms: number): void {
  Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);
}

async function main(): Promise<void> {
  const work = Number(process.argv[2] ?? 0) || 0;
  const component = new Component('relay');
  const chatter = component.connectIn('/chatter', 'example_interfaces/msg/String');
  const relay = component.connectOut('/relay', 'example_interfaces/msg/String');
  // The contract: the step only runs on data this recent.
  chatter.maxAge = 2.5;
  let previous = 0;
  const report = await component.run({ hz: 2, inputs: [chatter] }, (cycle) => {
    const held = cycle.number - previous - 1;
    previous = cycle.number;
    if (held > 0) console.log(`Cycle ${cycle.number}: fresh data after ${held} held cycles`);
    const news = chatter.updated();
    // Whatever is published from here on is for the next cycle.
    const message = chatter.get();
    if (message !== undefined) {
      console.log(`Cycle ${cycle.number}: heard '${message.data}' (${news ? 'new' : 'again'})`);
      relay.set({ data: `Relayed: ${message.data}` });
    }
    // A stretch with a name: `crom trace` shows it under `/relay:work`.
    if (work > 0) cycle.span('work', () => busy(work));
  });
  console.log(`Stopped: ${report.steps} steps, ${report.held} held cycles, ${report.deadlineMisses} late`);
}

init();
main();
