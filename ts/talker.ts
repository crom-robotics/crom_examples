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

// The ROS 2 demo talker, as a CROM component in TypeScript: `ros2 run crom_examples talker_ts`.
//
// Writes example_interfaces/msg/String on /chatter once per second. CROM components read it
// through shared memory; ROS 2 nodes, through cromd. The step runs in the thread of Node; a
// thread of CROM keeps the rate.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('talker');
  const chatter = component.connectOut('/chatter', 'example_interfaces/msg/String');
  await component.run({ hz: 1 }, (cycle) => {
    const data = `Hello World: ${cycle.number}`;
    console.log(`Publishing: '${data}'`);
    chatter.set({ data });
  });
}

main().catch((error: unknown) => {
  console.error(`talker: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
