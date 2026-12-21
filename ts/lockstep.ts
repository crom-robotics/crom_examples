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

// Cycles on the time of the domain: `ros2 run crom_examples lockstep_ts [work_ms] [seconds]`.
//
// Ten cycles per second, each step taking work_ms (150 if not given), for that many seconds
// of the domain (10). On the clock of the system, steps of 150 ms cannot keep 10 Hz and
// cycles are skipped; with a simulator that publishes /clock and waits for the cycles (see
// the README), every second of the simulation has its ten, however long they take.

import { Component, init } from '@crom/node';

// The work of a step: it holds the thread of Node, as a long computation would.
function busy(ms: number): void {
  Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms);
}

// The wall clock, in seconds.
const wallNow = (): number => Date.now() / 1000;

async function main(): Promise<void> {
  const numbers = process.argv.slice(2).filter((a) => /^\d+$/.test(a)).map(Number);
  const work = numbers[0] ?? 150;
  const seconds = numbers.length > 1 ? Math.max(numbers[1]!, 1) : 10;
  const component = new Component('lockstep');
  // The second of the domain's time being counted, its cycles, and when it began on the wall.
  let begin: number | undefined = undefined;
  let second = -1;
  let cycles = 0;
  let wall = wallNow();
  const report = await component.run({ hz: 10 }, (cycle) => {
    const now = Number(cycle.nowNs) / 1e9;
    if (cycle.timeReset) {
      console.log('The time started again');
      begin = undefined;
    }
    if (begin === undefined) {
      begin = now;
      second = -1;
    }
    const whole = Math.floor(now);
    if (whole !== second) {
      // The first second is only part of one: not said.
      if (second >= 0 && second >= begin) {
        console.log(`Second ${second}: ${cycles} cycles, ${(wallNow() - wall).toFixed(2)} s of wall time`);
      }
      second = whole;
      cycles = 0;
      wall = wallNow();
    }
    cycles++;
    busy(work);
    if (now - begin >= seconds) cycle.stop();
  });
  console.log(`Stopped: ${report.steps} steps, ${report.skipped} skipped`);
}

init();
main();
