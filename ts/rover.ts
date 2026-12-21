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

// One part of a robot whose modes are declared in `modes.system.yaml`.
//
// `ros2 run crom_examples rover_ts lidar|camera|pilot|stopper`.
//
// The lidar and the camera publish /scan and /image ten times per second. The pilot drives
// (on /cmd_vel) at max_speed, a parameter; it needs a recent /scan (300 ms at most) and uses
// the camera when there is one. The stopper holds the robot still. None of them knows about
// modes: the daemon activates and deactivates them, and gives the pilot its speed, as the
// mode says (crom mode load modes.system.yaml, then crom mode set degraded, crom mode, crom
// mode log).

import { Component, init } from '@crom/node';

async function main(): Promise<void> {
  const part = process.argv[2] ?? '';
  if (part === 'lidar' || part === 'camera') {
    const topic = part === 'lidar' ? '/scan' : '/image';
    const sensor = new Component(part);
    const out = sensor.connectOut(topic, 'example_interfaces/msg/String');
    console.log(`The ${part} publishes ${topic}`);
    await sensor.run({ hz: 10 }, (cycle) => out.set({ data: `${part} ${cycle.number}` }));
  } else if (part === 'pilot') {
    const pilot = new Component('pilot');
    const maxSpeed = pilot.param('max_speed', 1.0, { description: 'How fast to drive, in m/s', range: [0.0, 2.0] });
    const scan = pilot.connectIn('/scan', 'example_interfaces/msg/String');
    // No step without a recent scan: driving blind is not an option.
    scan.maxAge = 0.3;
    const image = pilot.connectIn('/image', 'example_interfaces/msg/String');
    const cmd = pilot.connectOut('/cmd_vel', 'example_interfaces/msg/String');
    let said = '';
    await pilot.run({ hz: 10, inputs: [scan, image] }, (cycle) => {
      const seeing = image.getFresh(0.3) !== undefined;
      const speed = maxSpeed.get() as number;
      const now = `${speed} ${seeing}`;
      if (said !== now) {
        console.log(`Cycle ${cycle.number}: driving at ${speed} m/s, ${seeing ? 'with' : 'without'} the camera`);
        said = now;
      }
      cmd.set({ data: `drive ${speed}` });
    });
  } else if (part === 'stopper') {
    const stopper = new Component('stopper');
    const cmd = stopper.connectOut('/cmd_vel', 'example_interfaces/msg/String');
    await stopper.run({ hz: 10 }, (cycle) => {
      if (cycle.number % 10 === 1) console.log(`Cycle ${cycle.number}: holding the robot still`);
      cmd.set({ data: 'stop' });
    });
  } else {
    console.error('usage: rover_ts lidar|camera|pilot|stopper');
    process.exitCode = 2;
  }
}

init();
main();
