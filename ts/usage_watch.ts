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

// What the system costs, look after look, in TypeScript (D-154): each machine, its CROM
// processes and their cycles, as `crom usage --json` says it, with the types of @crom/types.
// Crom Manager's Dashboard draws this; here each look is printed as JSON.
//
//     ros2 run crom_examples rover lidar &
//     ros2 run crom_examples usage_watch_ts 3
//
// Rates need two looks: the first says null for them, never zero. The looks are made in a
// worker, so they never hold the thread of Node.

import { init, systemWatchAsync } from '@crom/node';

async function main(): Promise<number> {
  const args = process.argv.slice(2);
  const looks = args.length === 0 ? 3 : Number(args[0]);
  if (args.length > 1 || !Number.isInteger(looks) || looks <= 0) {
    console.error('usage: usage_watch_ts [looks]');
    return 2;
  }
  // A watch of the domain of the environment: no component of its own.
  const watch = await systemWatchAsync();
  try {
    for (let look = 0; look < looks; look++) {
      if (look > 0) await new Promise<void>((done) => setTimeout(() => done(), 1000));
      console.log(JSON.stringify(await watch.usage()));
    }
  } finally {
    await watch.close();
  }
  return 0;
}

init();
main().then((code) => {
  process.exitCode = code;
});
