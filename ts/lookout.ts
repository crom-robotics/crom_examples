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

// A component that keeps an eye on the domain from its step: `ros2 run crom_examples lookout_ts`.
//
// Looking at a domain may take a while (the other machines are asked too), and a step never
// waits. So a step asks for the view once a second, and a later one takes it when it came:
//
//     50 Hz:   ask what `crom topic list` says, or take the answer; say what changed
//
//     lookout_ts          until Ctrl-C
//     lookout_ts 200      stop after 200 cycles
//
// Start and stop `talker` meanwhile.

import { Component, init } from '@crom/node';

async function main(): Promise<void> {
  const maxCycles = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);
  const me = new Component('lookout');
  const manager = me.manager();
  const ask = () => manager.systemView('topic list');
  let asked: ReturnType<typeof ask> | undefined;
  let seen = new Set<string>();

  await me.run({ hz: 50, maxCycles }, (cycle) => {
    if (!asked && Number(cycle.number) % 50 === 1) asked = ask();
    // Nothing yet: a later step looks again.
    const outcome = asked?.outcome();
    if (!outcome) return;
    asked = undefined;
    if (!outcome.told) {
      console.log(`not seen: ${outcome.why}`);
      return;
    }
    // Typed by @crom/types: the names of the topics.
    const topics = new Set(outcome.told.topics.map((topic) => topic.name));
    for (const topic of [...topics].filter((name) => !seen.has(name)).sort()) console.log(`new topic ${topic}`);
    for (const topic of [...seen].filter((name) => !topics.has(name)).sort()) console.log(`no more ${topic}`);
    seen = topics;
  });
}

init();
main();
