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

// Components that live as one, in TypeScript: `ros2 run crom_examples group_ts`.
//
// A robot leads; its base and its arm follow it. In TypeScript the code of the members goes
// in the leader's: going up the robot, then the base and the arm; going down, the other way
// round; and if one refuses to go up, the ones that went are taken back here.
//
// The arm refuses to be activated the first time: it is not calibrated yet. So the group
// starts inactive, and is taken further from outside:
//
//   crom lifecycle set /robot activate
//   crom lifecycle set /robot shutdown

import { Component } from '@crom/node';

const UP = new Set(['configure', 'activate']);
const BACK: Record<string, string> = { configure: 'cleanup', activate: 'deactivate' };

function main(): void {
  const robot = new Component('robot');
  const base = new Component('base');
  const arm = new Component('arm');
  base.follow(robot);
  arm.follow(robot);
  let calibrated = false;
  const members: [string, (name: string) => boolean][] = [
    ['base', () => true],
    [
      'arm',
      (name) => {
        if (name === 'activate' && !calibrated) {
          calibrated = true;
          console.log('arm: not calibrated yet: refused (calibrated now)');
          return false;
        }
        return true;
      },
    ],
  ];
  // The code of the group: the robot's, then its members' in order (reversed going down).
  const group = (name: string): boolean => {
    console.log(`robot: ${name}`);
    const order = UP.has(name) ? members : [...members].reverse();
    const done: string[] = [];
    for (const [who, code] of order) {
      console.log(`${who}: ${name}`);
      if (!code(name)) {
        // Those that went are taken back, the last first; and nobody changes state.
        for (const back of done.reverse()) console.log(`${back}: ${BACK[name] ?? name}`);
        return false;
      }
      done.push(who);
    }
    return true;
  };

  // Configured by hand; the cycles of the robot try to activate it, and the arm says no.
  robot.transition('configure', group);
  console.log('Waiting to be activated: crom lifecycle set /robot activate');
  robot
    .run({ hz: 2, onTransition: group }, (cycle) => console.log(`robot: cycle ${cycle.number}`))
    .then((report) => {
      // Ended another way (Ctrl-C): the group is shut down all the same, in order.
      if (robot.state !== 'finalized') robot.transition('shutdown', group);
      console.log(`Stopped: ${report.steps} cycles`);
    })
    .catch((error: unknown) => {
      console.error(`group: ${error instanceof Error ? error.message : String(error)}`);
      process.exitCode = 1;
    });
}

try {
  main();
} catch (error) {
  console.error(`group: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
}
