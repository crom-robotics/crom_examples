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

// A camera: `ros2 run crom_examples camera_ts`.
//
// Ten times per second publishes a 640x480 color image (900 KiB) on /image. A message this
// large is declared: the capacity of the topic is the image and its header, and it is fixed,
// so that its memory is taken once, at the start, and never grows.
//
//     camera_ts          until Ctrl-C
//     camera_ts 30       stop after 30 frames

import { Component, init } from '@crom/node';

const WIDTH = 640;
const HEIGHT = 480;

async function main(): Promise<void> {
  const frames = Number(process.argv[2] ?? 0) || 0;
  const component = new Component('camera');
  const pixels = WIDTH * HEIGHT * 3;
  // The pixels and some room for the header.
  const image = component.connectOut('/image', 'sensor_msgs/msg/Image', { capacity: pixels + 1024, fixed: true });
  // One row of colors; each frame shifts it a little.
  const row = Uint8Array.from({ length: WIDTH * 3 }, (_, i) => Math.floor(i / 3) & 0xff);
  const data = new Uint8Array(pixels);
  await component.run({ hz: 10, ...(frames > 0 ? { maxCycles: frames } : {}) }, (cycle) => {
    const n = cycle.number;
    const shift = ((n * 4) % WIDTH) * 3;
    const moved = new Uint8Array(row.length);
    moved.set(row.subarray(shift));
    moved.set(row.subarray(0, shift), row.length - shift);
    for (let y = 0; y < HEIGHT; y++) data.set(moved, y * row.length);
    const sec = Number(cycle.nowNs / 1_000_000_000n);
    const nanosec = Number(cycle.nowNs % 1_000_000_000n);
    image.set({
      header: { stamp: { sec, nanosec }, frame_id: 'camera' },
      width: WIDTH,
      height: HEIGHT,
      encoding: 'rgb8',
      step: WIDTH * 3,
      data,
    });
    if (n % 10 === 0) console.log(`Frame ${n}: ${WIDTH}x${HEIGHT} rgb8, ${pixels} bytes`);
  });
}

init();
main();
