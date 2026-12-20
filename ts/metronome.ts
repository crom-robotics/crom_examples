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

// How steady a cycle is in TypeScript: `ros2 run crom_examples metronome_ts`.
//
// A step that does nothing, a thousand times per second for five seconds (or the number of
// seconds given), and then how late the cycles started. Node is never real time: compare its
// figures with the ones of `metronome` and `metronome rt`.

import { Component, init } from '@crom/node';

async function main(): Promise<void> {
  const args = process.argv.slice(2);
  const numbers = args.filter((a) => /^\d+$/.test(a) && Number(a) > 0).map(Number);
  const seconds = numbers[0] ?? 5;
  const component = new Component('metronome');
  console.log(`1000 Hz for ${seconds} s...`);
  const report = await component.run({ hz: 1000, maxCycles: seconds * 1000 }, () => {});
  console.log(args.includes('rt') ? 'Real time is not offered in TypeScript: ordinary scheduling' : 'Ordinary scheduling');
  console.log(
    `${report.steps} cycles: latest start ${(report.maxLate * 1e6).toFixed(0)} us, ` +
      `longest step ${(report.maxStep * 1e6).toFixed(0)} us, ${report.deadlineMisses} late, ` +
      `${report.skipped} skipped`,
  );
}

init();
main();
