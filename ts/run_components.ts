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

// Several components in one process, run together: `ros2 run crom_examples run_components_ts`.
//
// A camera grabs ten images per second and a detector looks at each one as it comes: two
// components, each with its activity, given to one run. Each keeps its own life cycle
// (`crom lifecycle set /detector deactivate` stops only the detector), and the run ends when
// one of them ends.
//
//     run_components_ts        until Ctrl-C
//     run_components_ts 20     stop after 20 images

import { Component, Cycle, init, run } from '@crom/node';

class Camera extends Component {
  private readonly images = this.connectOut('/images', 'example_interfaces/msg/String');

  constructor(images?: number) {
    super('camera');
    this.activity('grab', { hz: 10, maxCycles: images ?? 0 }, (cycle) => this.grab(cycle));
  }

  grab(cycle: Cycle): void {
    this.images.set({ data: `image ${cycle.number}` });
  }
}

class Detector extends Component {
  private readonly images = this.connectIn('/images', 'example_interfaces/msg/String');

  constructor() {
    super('detector');
    // No clock: it runs when an image comes.
    this.activity('detect', { onNewData: [this.images] }, () => this.detect());
  }

  detect(): void {
    for (const [image] of this.images.drain()) console.log(`Detector: looked at ${image.data}`);
  }
}

async function main(): Promise<void> {
  const images = process.argv.slice(2).map(Number).find((n) => Number.isInteger(n) && n > 0);
  const [grabbed, looked] = await run(new Camera(images), new Detector());
  console.log(`Stopped: ${grabbed!.steps} images, ${looked!.steps} looks`);
}

init();
main();
