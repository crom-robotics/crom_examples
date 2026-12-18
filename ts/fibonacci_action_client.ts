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

// The action client of the ROS 2 tutorials, as a CROM component in TypeScript:
// `ros2 run crom_examples fibonacci_action_client_ts 10`.
//
// Asks /fibonacci for the first numbers of the sequence (order 10 if none is given), prints
// the news while they are computed, and the result. With a second number, it asks the
// server to stop after that many news: `fibonacci_action_client_ts 30 3`.

import { Component, type Outcome, type ResultOf } from '@crom/node';

const text = (m: { sequence: number[] }) => m.sequence.join(' ');
const pause = (ms: number) => new Promise<void>((resolve) => setTimeout(resolve, ms));

async function main(): Promise<number> {
  const [order = 10, stopAfter] = process.argv.slice(2, 4).map(Number);
  const component = new Component('fibonacci_action_client');
  const fibonacci = component.actionClient('/fibonacci', 'example_interfaces/action/Fibonacci');
  console.log(`Sending goal: order ${order}`);
  let outcome: Outcome<ResultOf<'example_interfaces/action/Fibonacci'>> | undefined;
  if (stopAfter === undefined) {
    // One call: wait for the server, send the goal, hear the news, get the result.
    outcome = await fibonacci.ask({ order }, { news: (news) => console.log(`Feedback: ${text(news)}`) });
  } else {
    // Or send it and look now and then, as the step of a component would.
    while (!fibonacci.ready()) await pause(20);
    fibonacci.send({ order });
    let heard = 0;
    while (outcome === undefined) {
      await pause(50);
      const news = fibonacci.feedback();
      if (news) {
        console.log(`Feedback: ${text(news)}`);
        if (++heard === stopAfter) {
          console.log('Asking the server to stop');
          fibonacci.stop();
        }
      }
      outcome = fibonacci.result();
    }
  }
  const how = { succeeded: 'Result', canceled: 'Canceled, with', aborted: 'Aborted, with' }[outcome.status];
  console.log(`${how}: ${text(outcome.result)}`);
  component.close();
  return outcome.status === 'aborted' ? 1 : 0;
}

main().then(
  (code) => {
    process.exitCode = code;
  },
  (error: unknown) => {
    console.error(`fibonacci_action_client: ${error instanceof Error ? error.message : String(error)}`);
    process.exitCode = 1;
  },
);
