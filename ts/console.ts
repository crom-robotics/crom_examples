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

// A console, in TypeScript: what a tool that manages a system does (Crom Manager does it in a
// browser), without being a component itself. It says every parameter of a component with
// its value, takes it through a transition if asked, and says what the audit trail wrote:
// the change, in the name of whoever the console acts for (CROM_ACTOR).
//
//     ros2 run crom_examples run_reconfigure &
//     CROM_ACTOR=console:alice ros2 run crom_examples console_ts /robot deactivate
//
// Each answer is printed as JSON, as a console passes it to its page.

import { init, systemManager, systemViewAsync } from '@crom/node';

type Transition = 'configure' | 'activate' | 'deactivate' | 'cleanup' | 'shutdown';

async function main(): Promise<number> {
  const [node, transition, ...rest] = process.argv.slice(2);
  if (node === undefined || rest.length > 0) {
    console.error('usage: console_ts <component> [configure|activate|deactivate|cleanup|shutdown]');
    return 2;
  }
  // The domain of the environment, asked as this program: no component of its own. Waiting
  // never holds the thread of Node.
  const manager = systemManager(5);
  try {
    const described = await manager.systemView('param describe', node).wait(10);
    if (!described.done) throw new Error(described.why);
    console.log(JSON.stringify(described.told));
    if (transition !== undefined) {
      const outcome = await manager.transition(node, transition as Transition).wait(10);
      console.log(`${node} ${transition}: ${outcome.done ? 'done' : `not done (${outcome.why})`}`);
    }
  } finally {
    manager.close();
  }
  // Who changed what in the last minute, this console among them.
  console.log(JSON.stringify(await systemViewAsync('audit', '1min')));
  return 0;
}

init();
main().then((code) => {
  process.exitCode = code;
});
