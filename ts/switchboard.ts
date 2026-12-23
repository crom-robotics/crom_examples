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

// A switchboard, in TypeScript: points a port of a running component at one topic after
// another. From outside, as a GUI that rewires a system would (or `crom remap`):
//
//     ros2 run crom_examples listener_ts &
//     ros2 run crom_examples talker_ts --ros-args -r chatter:=/chatter2 &
//     ros2 run crom_examples switchboard_ts /listener /chatter /chatter2 /chatter
//
// The listener hears the talker only while its input points at /chatter2. At the end,
// every port of the component goes back where it was declared.

import { init, remote } from '@crom/node';

const pause = (ms: number) => new Promise<void>((resolve) => setTimeout(resolve, ms));

async function main(): Promise<number> {
  const [node, port, ...topics] = process.argv.slice(2);
  if (node === undefined || port === undefined || topics.length === 0) {
    console.error('usage: switchboard_ts <component> <port> <topic>...');
    return 2;
  }
  for (const component of remote.ports()) {
    if (component.node === node) {
      for (const p of component.ports) console.log(`${node}: ${p.kind} ${p.declared} -> ${p.current}`);
    }
  }
  // The whole plan checked first, where the component runs: nothing changes if any of it
  // could not be done. The calls that wait go to a worker: this thread stays free.
  for (const topic of topics) await remote.checkAsync(node, { [port]: topic });
  for (const topic of topics) {
    // All or nothing, and done between two cycles of the component.
    for (const done of await remote.remapAsync(node, { [port]: topic })) console.log(`${node}: ${done.port} ${done.before} -> ${done.now}`);
    await pause(1000);
  }
  for (const done of await remote.resetAsync(node)) console.log(`${node}: ${done.port} back to ${done.now}`);
  return 0;
}

init();
main().then((code) => {
  process.exitCode = code;
});
