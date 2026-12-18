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

// A program that sees and asks another component, in TypeScript:
// `ros2 run crom_examples supervisor_ts`.
//
// It looks at `relay` without touching it: its life cycle and its cycles (what `crom ps`
// shows) and the rate of its topic `/relay`, measured without subscribing (what `crom top`
// shows). Then it takes it out of work and back, asking without waiting and following how it
// went (what `crom lifecycle set` does). Start `talker` and `relay` first.

import { Component, type AskedOutcome, type ComponentView } from '@crom/node';

const pause = (ms: number) => new Promise<void>((resolve) => setTimeout(resolve, ms));
const said = (asked: AskedOutcome) => (asked.done ? 'done' : `not done (${asked.why ?? ''})`);

async function main(): Promise<number> {
  const me = new Component('supervisor');
  // Until relay runs.
  const deadline = Date.now() + 10_000;
  let seen: ComponentView | undefined;
  for (;;) {
    try {
      seen = me.observe('/relay');
      if (seen.state === 'active') break;
    } catch {
      // Not there yet.
    }
    if (Date.now() > deadline) {
      console.error('supervisor: /relay is not running (start talker and relay first)');
      return 1;
    }
    await pause(100);
  }
  const first = seen.cycles[0];
  const hz = first ? 1 / first.period : 0;
  console.log(`/relay: active, ${seen.cycles.length} cycle(s), the first at ${hz.toFixed(1)} Hz`);
  // Its topic, between two looks.
  const watch = me.topicWatch('/relay');
  watch.look();
  await pause(2000);
  const topic = watch.look();
  console.log(`/relay (topic): ${topic.writers} writer(s), ${(topic.hz ?? 0).toFixed(1)} per second`);
  // Out of work and back, without waiting; here there is nothing else to do: it waits.
  const manager = me.manager();
  console.log(`deactivate: ${said(await manager.transition('/relay', 'deactivate').wait(5))}`);
  console.log(`/relay: ${me.observe('/relay').state ?? 'unknown'}`);
  console.log(`activate: ${said(await manager.transition('/relay', 'activate').wait(5))}`);
  return 0;
}

main().then(
  (code) => {
    process.exitCode = code;
  },
  (error: unknown) => {
    console.error(`supervisor: ${error instanceof Error ? error.message : String(error)}`);
    process.exitCode = 1;
  },
);
