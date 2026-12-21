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

import { Component, init, ok } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('listener');
  const chatter = component.connectIn('/chatter', 'example_interfaces/msg/String');
  while (ok()) {
    // Sleeps until something is written, the event loop going on meanwhile: no rate to choose.
    if (await chatter.wait(1)) {
      // Every writer of the topic is heard, even when several publish at once.
      for (const [message] of chatter.drain()) console.log(`I heard: [${message.data}]`);
    }
  }
}

init();
main();
