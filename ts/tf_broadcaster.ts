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

// A component that tells where frames are, in TypeScript: `ros2 run crom_examples tf_broadcaster_ts`.
//
// A planet goes round the origin of `world`, once every twelve seconds or so, and a moon
// hangs half a metre from it. Fifty times per second the step tells where the planet is,
// on /tf; where the moon is with respect to the planet never changes, and is told once, on
// /tf_static. `tf_listener_ts` asks where the moon is, and so can
// `ros2 run tf2_ros tf2_echo world moon`.

import { Component, Transform } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('tf_broadcaster');
  const tf = component.tfBroadcaster();
  tf.sendStatic('planet', 'moon', Transform.fromTranslation(0.5, 0, 0));
  console.log('Telling where the planet and its moon are');
  // On the clock of the domain, as the stamps: a simulator or a recording sets the pace.
  let start: bigint | undefined;
  await component.run({ hz: 50 }, (cycle) => {
    start ??= cycle.nowNs;
    // Half a radian per second, two metres from the origin, looking where it goes.
    const angle = (0.5 * Number(cycle.nowNs - start)) / 1e9;
    tf.send('world', 'planet', cycle.nowNs, Transform.fromXyYaw(2 * Math.cos(angle), 2 * Math.sin(angle), angle + Math.PI / 2));
  });
}

main().catch((error: unknown) => {
  console.error(`tf_broadcaster: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
