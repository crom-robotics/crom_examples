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

// A component with a fast part and a slow one: `ros2 run crom_examples two_rates_ts`.
//
// A controller that plans five times per second, and commands fifty times per second on what
// a sensor reads a hundred times per second. In TypeScript every step runs in the thread of
// Node, so there is no loop of stages as in the other languages: three runs, each with its
// cycles in a thread of CROM and its line in `crom ps`:
//
//     /sensor,           100 Hz:   reads
//     /controller:fast,   50 Hz:   commands on what the sensor read (an activity)
//     /controller,         5 Hz:   plans, and drives the life cycle of the controller
//
// `crom lifecycle set /controller deactivate` stops the controller, plans and commands.
//
//     two_rates_ts          until Ctrl-C
//     two_rates_ts 10       stop after 10 plans

import { Component, init } from '@crom/node';

async function main(): Promise<void> {
  const plans = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);
  const sensor = new Component('sensor');
  const controller = new Component('controller');
  let readings = 0;
  let commands = 0;
  let ended = false;

  const read = sensor.run({ hz: 100 }, (cycle) => {
    readings++;
    if (ended) cycle.stop();
  });
  const command = controller.run({ hz: 50, name: 'fast' }, (cycle) => {
    commands++;
    if (ended) cycle.stop();
  });
  const planned = await controller.run({ hz: 5 }, (cycle) => {
    console.log(`Plan ${cycle.number}: ${commands} commands on ${readings} readings so far`);
    if (plans !== undefined && cycle.number >= plans) cycle.stop();
  });
  // The others end with the plan.
  ended = true;
  const [whole, fast] = await Promise.all([read, command]);
  console.log(`Stopped: ${planned.steps} plans, ${fast.steps} commands on ${whole.steps} readings`);
}

init();
main();
