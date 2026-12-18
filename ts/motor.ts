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

// A motor loop on a schedule, in a program that is not a component: `ros2 run crom_examples motor_ts`.
//
// A program of yours takes from CROM a schedule and `crom ps` for some of its code, without
// making a component: its runs are of the process, which CROM sees as the program
// (`/motor_ts`) and ROS 2 does not see at all:
//
//   control, 500 Hz:   drives a (simulated) motor toward the speed last asked, within
//                      2 m/s²; brakes when the last order is older than 0.2 s
//   teleop,   10 Hz:   whoever gives the orders: asks for 0.5 m/s for two seconds,
//                      and then goes silent (a teleop that died)
//   report,   10 Hz:   says what the motor really does
//
// A thread of CROM keeps each rate; every step runs in the thread of Node, one after
// another, so what one decides and another uses is a plain variable, with no lock, no
// mailbox and no shared state. There is no real time in TypeScript: the same program in
// Rust, C++ or Ada asks for it.
//
//   motor_ts          until Ctrl-C
//   motor_ts 30       stop after 30 reports (3 s)
//
//   crom ps                                 # /motor_ts at 500 Hz, /motor_ts:teleop, /motor_ts:report
//   crom lifecycle set /motor_ts deactivate # the loop stops, the motor braked

import { run } from '@crom/node';

async function main(): Promise<void> {
  const reports = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);

  // The motor: its speed, in m/s, the speed last asked, and when it was asked.
  let speed = 0;
  let wanted = 0;
  let askedAt: bigint | undefined;
  const tooOld = 200_000_000n; // 0.2 s, in nanoseconds
  let ended = false;

  // The control loop: the main run of the process, which also drives its life cycle
  // (`crom lifecycle set /motor_ts ...`): out of work, braked.
  const control = run(
    {
      hz: 500,
      onTransition: (transition) => {
        if (transition === 'deactivate' || transition === 'shutdown') speed = 0;
        return true;
      },
    },
    (cycle) => {
      // Never a stale order: without a recent one, brake.
      const fresh = askedAt !== undefined && cycle.nowNs - askedAt < tooOld;
      const target = fresh ? wanted : 0;
      const most = 2.0 * 0.002;
      speed += Math.min(Math.max(target - speed, -most), most);
      // All end together: when report ends, the others end with it.
      if (ended) cycle.stop();
    },
  );

  // Whoever gives the orders: here, a teleop that dies after two seconds.
  const teleop = run({ hz: 10, name: 'teleop' }, (cycle) => {
    if (cycle.number <= 20) {
      wanted = 0.5;
      askedAt = cycle.nowNs;
    }
    if (ended) cycle.stop();
  });

  // What the motor really does, ten times per second.
  const report = run({ hz: 10, name: 'report' }, (cycle) => {
    console.log(`Report ${cycle.number}: speed ${speed.toFixed(2)} m/s`);
    if (reports !== undefined && cycle.number >= reports) cycle.stop();
  });

  await report;
  ended = true;
  await teleop;
  const done = await control;
  console.log(`Stopped: ${done.steps} control steps, ${done.deadlineMisses} late`);
}

main().catch((error: unknown) => {
  console.error(`motor: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
