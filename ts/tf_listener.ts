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

// A component that asks where a frame is, in TypeScript: `ros2 run crom_examples tf_listener_ts`.
//
// Twice per second it says where `moon` is in `world` right now (two other frames can be
// given: `tf_listener_ts map base_link`). "Right now" is always a little ahead of the last
// transform that was told: the answer is then where the frame would be by going on at the
// speed it had, and it is said so. A lookup never waits: when the transform is not there,
// the step says why and asks again in its next cycle.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const frames = process.argv.slice(2).filter((a) => !a.startsWith('-'));
  const target = frames[0] ?? 'world';
  const source = frames[1] ?? 'moon';
  const component = new Component('tf_listener');
  const tf = component.tf();
  await component.run({ hz: 2 }, (cycle) => {
    const found = tf.at(target, source, cycle.nowNs);
    if (!found) {
      console.log(`Cycle ${cycle.number}: not known yet: ${tf.why}`);
      return;
    }
    const [x, y, z] = found.transform.translation.map((v) => v.toFixed(2));
    const how = found.extrapolated ? ' (a little ahead of what was told)' : '';
    console.log(`Cycle ${cycle.number}: ${source} is at (${x}, ${y}, ${z}) in ${target}, turned ${found.transform.yaw.toFixed(2)} rad${how}`);
  });
}

main().catch((error: unknown) => {
  console.error(`tf_listener: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
