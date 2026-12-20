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

// A talker whose topic never leaves this machine, in TypeScript.
//
// Writes example_interfaces/msg/String on /chatter once per second, declared local: the
// components of this machine hear it, ROS 2 nodes and other machines do not, even when they
// subscribe to /chatter. `crom why /chatter` says so.

import { Component, init } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('local_talker');
  const chatter = component.connectOut('/chatter', 'example_interfaces/msg/String', { local: true });
  await component.run({ hz: 1 }, (cycle) => {
    const data = `Hello World: ${cycle.number}`;
    console.log(`Publishing here only: '${data}'`);
    chatter.set({ data });
  });
}

init();
main();
