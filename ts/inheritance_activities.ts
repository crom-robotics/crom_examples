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
// `ros2 run crom_examples inheritance_activities_ts`.
//
// Like inheritance_ts, with two runs of the component instead of one, each with its rate:
//
//     count,  10 Hz:   adds 1 to x (its main run)
//     report,  1 Hz:   says x (an activity, which follows the life cycle of the main run)
//
//     inheritance_activities_ts        until Ctrl-C
//     inheritance_activities_ts 5      stop after 5 reports
//
// Node runs every step in its one thread: x needs no lock.

import { Component, Cycle, init } from '@crom/node';

class MyCromNode extends Component {
  private x = 1.0;
  private ended = false;

  constructor(private readonly reports?: number) {
    super('my_crom_node');
  }

  count(cycle: Cycle): void {
    this.x += 1.0;
    // Both end together: when report ends, count ends with it.
    if (this.ended) cycle.stop();
  }

  report(cycle: Cycle): void {
    this.info(`report ${cycle.number}, x = ${this.x}`);
    if (this.reports !== undefined && cycle.number >= this.reports) cycle.stop();
  }

  // Both runs, each with a method of this node as its step, until report ends.
  async runAll(): Promise<void> {
    const counting = this.run({ hz: 10 }, (cycle) => this.count(cycle));
    const reported = await this.run({ hz: 1, name: 'report' }, (cycle) => this.report(cycle));
    this.ended = true;
    const counted = await counting;
    console.log(`${counted.steps} counts, ${reported.steps} reports`);
  }
}

async function main(): Promise<void> {
  const reports = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);
  await new MyCromNode(reports).runAll();
}

init();
main();
