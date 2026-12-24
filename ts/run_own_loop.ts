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

// The program's own loop, without a schedule of CROM: `ros2 run crom_examples run_own_loop_ts`.
//
// For a program that has a loop of its own: it waits for /chatter (wait() lets the event
// loop go on until something comes, with no rate to choose) and drains what came. CROM does
// not schedule it: no deadline, no life cycle, nothing in `crom ps` but its ports. The
// preferred way is an activity on its data and run (listener_ts).
//
//     run_own_loop_ts        until Ctrl-C
//     run_own_loop_ts 5      stop after 5 messages

import { Component, init, ok } from '@crom/node';

async function main(): Promise<void> {
  const most = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0) ?? 0;
  const component = new Component('own_loop');
  const chatter = component.connectIn('/chatter', 'example_interfaces/msg/String');
  let heard = 0;
  while (ok() && (most === 0 || heard < most)) {
    if (await chatter.wait(1.0)) {
      for (const [message] of chatter.drain()) {
        console.log(`I heard: [${message.data}]`);
        heard++;
      }
    }
  }
  component.close();
}

init();
main();
