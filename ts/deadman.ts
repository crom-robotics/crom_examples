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

// A dead man's handle, in TypeScript (Aud-8): `deadman_ts teleop [orders]` or `deadman_ts driver`.
//
// The teleop publishes an order on /cmd ten times per second, each good for 0.3 s after it is
// published ({ validFor: 0.3 }); after `orders` of them (default 30) it goes silent, as a
// teleop whose operator let go, but it does not leave. The driver reads /cmd ten times per
// second and declares nothing: past its 0.3 s the last order is as none, and it stops.

import { Component, init } from '@crom/node';

const STRING = 'example_interfaces/msg/String';

async function main(): Promise<void> {
  const [role, count] = process.argv.slice(2);
  if (role === 'teleop') {
    const orders = count !== undefined && /^\d+$/.test(count) ? Number(count) : 30;
    const component = new Component('teleop');
    const cmd = component.connectOut('/cmd', STRING, { validFor: 0.3 });
    let sent = 0;
    await component.run({ hz: 10 }, () => {
      if (sent < orders) {
        cmd.set({ data: 'forward 0.5' });
        sent++;
        if (sent === orders) console.log(`Teleop: the operator let go after ${sent} orders`);
      }
    });
  } else if (role === 'driver') {
    const component = new Component('driver');
    const cmd = component.connectIn('/cmd', STRING);
    await component.run({ hz: 10 }, () => {
      const order = cmd.get();
      console.log(order !== undefined ? `Driver: ${order['data']}` : 'Driver: no valid order, stopped');
    });
  } else {
    console.error('usage: deadman_ts teleop [orders] | deadman_ts driver');
    process.exitCode = 2;
  }
}

init();
main();
