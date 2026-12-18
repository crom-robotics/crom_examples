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

// The ROS 2 demo client, as a CROM component in TypeScript:
// `ros2 run crom_examples add_two_ints_client_ts 2 3`.
//
// Asks /add_two_ints for the sum of two numbers (2 and 3 if none are given) and prints the
// answer.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const [a = '2', b = '3'] = process.argv.slice(2);
  const component = new Component('add_two_ints_client');
  const service = component.client('/add_two_ints', 'example_interfaces/srv/AddTwoInts');
  // One call: wait for the server, ask, and get the answer, away from the thread of Node.
  const response = await service.ask({ a: BigInt(a), b: BigInt(b) }, 10);
  console.log(`Result of add_two_ints: ${response['sum']}`);
  service.close();
  component.close();
}

main().catch((error: unknown) => {
  console.error(`add_two_ints_client: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
