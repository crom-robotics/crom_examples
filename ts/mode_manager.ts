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

// A program that manages the modes of the system (D-105), in TypeScript:
// `ros2 run crom_examples mode_manager_ts`, beside the rover of `modes.system.yaml`.
//
// The rules of the system only go down: without the lidar, the robot stops in safe_stop and
// stays there. This component brings it back: it reads the mode on /crom/mode and, while it
// is safe_stop, asks for nominal every 3 s and says how it went. Asking never waits, inside
// the step too; the outcome comes in a later step.

import { Component, type ModeRequest } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('mode_manager');
  // Made before it runs: it has a thread of its own, which sends what the step asks.
  const modes = component.modes();
  const mode = component.connect('/crom/mode', 'std_msgs/msg/String');
  let asked: ModeRequest | undefined;
  let since = 0;
  console.log('Watching the mode of the system');
  await component.run({ hz: 1, inputs: [mode] }, (cycle) => {
    const now = (mode.get()?.['data'] as string | undefined) ?? '';
    since += 1;
    if (asked) {
      const outcome = asked.outcome();
      if (outcome) {
        if (outcome.reached) console.log(`Cycle ${cycle.number}: back in nominal`);
        else console.log(`Cycle ${cycle.number}: not yet, in ${outcome.now ?? ''} (${outcome.why ?? ''})`);
        asked.close();
        asked = undefined;
      }
    } else if (now === 'safe_stop' && since >= 3) {
      console.log(`Cycle ${cycle.number}: in safe_stop, trying nominal`);
      // Why, for `crom mode log`.
      asked = modes.set('nominal', 'three cycles in safe_stop');
      since = 0;
    }
  });
}

main().catch((error: unknown) => {
  console.error(`mode_manager: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
