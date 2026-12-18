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

// The action of the ROS 2 tutorials, served by a CROM component in TypeScript:
// `ros2 run crom_examples fibonacci_action_server_ts`.
//
// Serves example_interfaces/action/Fibonacci on /fibonacci: asked for an order, it computes
// that many numbers of the sequence, one per cycle, and tells each as news. There is no
// callback: five times per second the step asks for the goal to work on, moves it one
// number forward, and says how it is going or how it ended.

import { Component } from '@crom/node';

async function main(): Promise<void> {
  const component = new Component('fibonacci_action_server');
  // The orders whose numbers fit in the message: the others never reach the step.
  const fibonacci = component.serveAction('/fibonacci', 'example_interfaces/action/Fibonacci', {
    accept: (goal) => (goal['order'] as number) >= 0 && (goal['order'] as number) <= 45,
  });
  console.log('Ready to compute Fibonacci sequences');
  let sequence: number[] = [];
  await component.run({ hz: 5 }, () => {
    const goal = fibonacci.goal();
    if (!goal) return;
    const order = goal['order'] as number;
    if (fibonacci.started) {
      console.log(`Working on a goal: order ${order}`);
      sequence = [0, 1];
    }
    if (fibonacci.stopRequested()) {
      console.log(`Stopped after ${sequence.length} numbers`);
      fibonacci.canceled({ sequence });
    } else if (sequence.length >= order + 2) {
      console.log('Goal reached');
      fibonacci.succeed({ sequence });
    } else {
      sequence.push((sequence.at(-1) as number) + (sequence.at(-2) as number));
      fibonacci.feedback({ sequence });
    }
  });
}

main().catch((error: unknown) => {
  console.error(`fibonacci_action_server: ${error instanceof Error ? error.message : String(error)}`);
  process.exitCode = 1;
});
