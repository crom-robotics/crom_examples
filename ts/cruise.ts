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

// A component with parameters, in TypeScript: `ros2 run crom_examples cruise_ts`.
//
// Twice per second it says how fast it is going, on the console and on /cruise. How fast is
// a parameter, max_speed, declared with its limits: between 0 and 2 m/s. It can be given
// when the component starts and changed while it runs:
//
//     ros2 run crom_examples cruise_ts --ros-args -p max_speed:=0.5
//     ros2 param set /cruise max_speed 1.5
//
// There is no callback: the step reads the parameter like it reads an input, a change is
// applied between two steps, and one that breaks what was declared (max_speed 9) is refused
// before it reaches the component.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('cruise');
  const maxSpeed = component.param('max_speed', 1.0, { description: 'How fast to go, in m/s', range: [0, 2] });
  const label = component.param('label', 'Cruising');
  // Said once, when it starts: nobody changes it afterwards.
  const wheels = component.param('wheels', 4n, { readOnly: true });
  const cruise = component.connectOut('/cruise', 'example_interfaces/msg/String');
  console.log(`${wheels.get()} wheels, at most ${maxSpeed.get()} m/s`);
  const report = await component.run({ hz: 2 }, (cycle) => {
    if (maxSpeed.updated()) console.log(`max_speed is now ${maxSpeed.get()} m/s`);
    // The same value from the start of the step to its end, whatever is asked meanwhile.
    const text = `${label.get()} at ${maxSpeed.get()} m/s`;
    console.log(`Cycle ${cycle.number}: ${text}`);
    cruise.set({ data: text });
  });
  console.log(`Stopped: ${report.steps} steps`);
}

main().catch((error: unknown) => {
  console.error(`cruise: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
