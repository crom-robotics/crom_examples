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

// A talker that adds a check to what it says, in TypeScript (D-110).
//
// Writes example_interfaces/msg/String on /chatter once per second, each message checked
// ({ integrity: true }): a reader that checks takes it, and refuses what is damaged on its
// way or written by someone who adds no check.

import { Component, init } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('checked_talker');
  const chatter = component.connectOut('/chatter', 'example_interfaces/msg/String', { integrity: true });
  await component.run({ hz: 1 }, (cycle) => {
    const data = `Checked hello: ${cycle.number}`;
    console.log(`Publishing checked: '${data}'`);
    chatter.set({ data });
  });
}

init();
main();
