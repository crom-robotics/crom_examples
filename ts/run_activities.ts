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

// A component written as a class whose activities are its own methods:
// `ros2 run crom_examples run_activities_ts`.
//
// Like run_timer_ts, with two activities instead of one step, each in a thread CROM makes
// that hands its steps to the thread of Node:
//
//     count,  10 Hz:   adds 1 to x
//     report,  1 Hz:   says x
//
// One life cycle for both: `crom lifecycle set /my_crom_node deactivate` stops them.
//
//     run_activities_ts        until Ctrl-C
//     run_activities_ts 5      stop after 5 reports
//
// `crom ps` shows `/my_crom_node`, `/my_crom_node:count` and `/my_crom_node:report`. Node
// runs every step in its one thread: x needs no lock.

import { Component, Cycle, init, run } from '@crom/node';

class MyCromNode extends Component {
  private x = 1.0;

  constructor(private readonly reports?: number) {
    super('my_crom_node');
    // Each activity: a method of this object and when it runs. The component keeps them.
    this.activity('count', { hz: 10 }, (cycle) => this.count(cycle));
    this.activity('report', { hz: 1 }, (cycle) => this.report(cycle));
  }

  count(_cycle: Cycle): void {
    this.x += 1.0;
  }

  report(cycle: Cycle): void {
    this.info(`report ${cycle.number}, x = ${this.x}`);
    if (this.reports !== undefined && cycle.number >= this.reports) cycle.stop();
  }
}

async function main(): Promise<void> {
  const reports = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);
  // Both run until one ends (here, report): the other ends with it.
  const [counted, reported] = await run(new MyCromNode(reports));
  console.log(`${counted!.steps} counts, ${reported!.steps} reports`);
}

init();
main();
