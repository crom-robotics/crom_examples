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

// The ROS 2 demo service, served by a CROM component in TypeScript:
// `ros2 run crom_examples add_two_ints_server_ts`.
//
// Serves example_interfaces/srv/AddTwoInts on /add_two_ints. There is no callback: a
// hundred times per second the step looks at the requests that arrived and answers them.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('add_two_ints_server');
  const service = component.serve('/add_two_ints', 'example_interfaces/srv/AddTwoInts');
  console.log('Ready to add two ints');
  await component.run({ hz: 100 }, () => {
    for (let taken = service.take(); taken; taken = service.take()) {
      const { a, b } = taken.request as { a: bigint; b: bigint };
      console.log(`Incoming request a: ${a} b: ${b}`);
      // The sum of two 64-bit numbers, as it is everywhere else.
      service.reply(taken, { sum: BigInt.asIntN(64, a + b) });
    }
  });
}

main().catch((error: unknown) => {
  console.error(`add_two_ints_server: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
