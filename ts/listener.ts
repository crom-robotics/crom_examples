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

// The ROS 2 demo listener, as a CROM component in TypeScript: `ros2 run crom_examples
// listener_ts`.
//
// Reads example_interfaces/msg/String from /chatter, whoever writes it: another CROM
// component through shared memory, or a ROS 2 node through cromd.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('listener');
  const chatter = component.connect('/chatter', 'example_interfaces/msg/String');
  await component.run({ hz: 100 }, () => {
    const message = chatter.take();
    if (message) console.log(`I heard: [${message['data'] as string}]`);
  });
}

main().catch((error: unknown) => {
  console.error(`listener: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
