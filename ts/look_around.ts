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

// What a tool outside CROM sees of a domain, in TypeScript: `ros2 run crom_examples look_around_ts`.
//
// It asks the core what `crom topic list` and `crom ps` say (D-125), as their `--json` says
// it, typed by @crom/types, and tells the topics with their types and the components with
// their place. Start `talker` first.

import { Component, CromError } from '@crom/node';

try {
  const me = new Component('look_around');
  for (const topic of me.systemView('topic list').topics) {
    console.log(`topic ${topic.name} [${topic.types.join(', ')}]`);
  }
  for (const node of me.systemView('ps').nodes) {
    console.log(`component ${node.node} (${node.where})`);
  }
  me.close();
} catch (e) {
  console.error(`look_around: ${e instanceof CromError ? e.message : String(e)}`);
  process.exitCode = 1;
}
