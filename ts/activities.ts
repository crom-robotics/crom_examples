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

// A component with two activities, in TypeScript: `ros2 run crom_examples activities_ts`.
//
// A wheel base that commands its motors every 2 ms and plans every 100 ms. Each activity
// has its cycles in a thread of CROM, with its rate; their steps run in the thread of Node,
// one after another, so what plan decides and tells control is a plain variable:
//
//   control, 500 Hz:   writes /wheels/command at the speed plan last decided, and brakes
//                      when it is told to (the main run: it drives the life cycle)
//   plan,     10 Hz:   decides the speed and, once, says "brake"
//
// One life cycle for both: `crom lifecycle set /base deactivate` stops them, and `activate`
// starts them again.
//
//   activities_ts          until Ctrl-C
//   activities_ts 10       stop after 10 plans
//
// `crom ps` shows /base and /base:plan, each with its rate.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const plans = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);
  const base = new Component('base');
  const motors = base.connectOut('/wheels/command', 'example_interfaces/msg/String');
  // What plan decides and control applies, and what plan tells control once.
  let speed = '0.0';
  const notices: string[] = [];
  let ended = false;
  let commands = 0;

  const control = base.run({ hz: 500 }, (cycle) => {
    for (const notice of notices.splice(0)) console.log(`Control: ${notice} at command ${cycle.number}`);
    motors.set({ data: `command ${cycle.number} at speed ${speed}` });
    commands++;
    // Both end together: when plan ends, control ends with it.
    if (ended) cycle.stop();
  });
  const plan = base.run({ hz: 10, name: 'plan' }, (cycle) => {
    speed = (cycle.number / 10).toFixed(1);
    if (cycle.number === 3) notices.push('brake');
    console.log(`Plan ${cycle.number}: ${commands} commands so far`);
    if (plans !== undefined && cycle.number >= plans) cycle.stop();
  });
  const planned = await plan;
  ended = true;
  const controlled = await control;
  console.log(`Stopped: ${planned.steps} plans, ${controlled.steps} commands`);
}

main().catch((error: unknown) => {
  console.error(`activities: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
