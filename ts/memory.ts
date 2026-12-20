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

// How much memory a topic takes, and how it grows, in TypeScript.
//
// Once per second publishes a longer note on two topics. /notes is elastic, the default: it
// starts small and its memory grows when a note does not fit, with nothing lost.
// /notes_fixed is declared fixed with 2 KiB, as real time needs: its memory never grows,
// and a note that does not fit is refused. `crom topic info /notes` says how often it grew.

import { Component, CromError, init, Status } from '@crom/node';

const STRING = 'example_interfaces/msg/String';

async function main(): Promise<void> {
  const component = new Component('memory');
  const notes = component.connectOut('/notes', STRING);
  const fixed = component.connectOut('/notes_fixed', STRING, { capacity: 2048, fixed: true });
  await component.run({ hz: 1 }, (cycle) => {
    const note = { data: `note ${cycle.number}: ${'x'.repeat(1500 * cycle.number)}` };
    notes.set(note);
    console.log(`A note of ${note.data.length} characters: /notes has room for ${notes.capacity} bytes`);
    try {
      fixed.set(note);
      console.log('  /notes_fixed took it too');
    } catch (e) {
      if (!(e instanceof CromError) || e.status !== Status.TooLarge) throw e;
      console.log(`  /notes_fixed refused it: it never grows past ${fixed.capacity} bytes`);
    }
  });
}

init();
main();
