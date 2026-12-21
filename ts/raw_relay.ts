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

// A relay of bytes: `ros2 run crom_examples raw_relay_ts /chatter example_interfaces/msg/String`.
//
// It reads a topic by the name of its type, its messages as CDR bytes (D-94, D-125), and
// publishes them as they came on `<topic>_raw`: what a bridge or a recorder does, for any type
// installed, without a class for it. Start `talker` first.

import { Component, init } from '@crom/node';

async function main(topic: string, type: string): Promise<void> {
  const me = new Component('raw_relay');
  const source = me.connectInGeneric(topic, type);
  const sink = me.connectOutGeneric(`${topic}_raw`, type);
  let relayed = 0;
  while (relayed < 10) {
    if (!(await source.wait(1.0))) continue;
    for (const [data] of source.drain()) {
      sink.set(data);
      relayed++;
      console.log(`Relayed ${data.length} bytes of ${type}`);
    }
  }
  me.close();
}

init();
main(process.argv[2] ?? '/chatter', process.argv[3] ?? 'example_interfaces/msg/String');
