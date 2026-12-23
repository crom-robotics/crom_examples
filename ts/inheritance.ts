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

// A component written as a class: `ros2 run crom_examples inheritance_ts`.
//
// MyCromNode extends Component with a method step, which run calls at 10 Hz:
//
//     inheritance_ts          until Ctrl-C
//     inheritance_ts 50       stop after 50 cycles

import { Component, Cycle, init } from '@crom/node';

class MyCromNode extends Component {
  private x = 1.0;

  constructor() {
    super('my_crom_node');
  }

  step(cycle: Cycle): void {
    this.x += 1.0;
    if (cycle.number % 10 === 0) this.info(`cycle ${cycle.number}, x = ${this.x}`);
  }
}

async function main(): Promise<void> {
  const cycles = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);
  const node = new MyCromNode();
  const report = await node.run({ hz: 10, maxCycles: cycles }, (cycle) => node.step(cycle));
  console.log(`${report.steps} steps, ${report.deadlineMisses} late`);
}

init();
main();
