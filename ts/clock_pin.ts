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

// The clock of the domain from a program: `ros2 run crom_examples clock_pin_ts [PIN]`.
//
// It pins the clock as `crom clock pin` does (`system` by default; `sim`, `gazebo
// [<world>]`), says what it is pinned to, and takes the pin away (D-125). A pin lasts while
// the daemon of the domain lives: start `talker` first.

import { clock, CromError } from '@crom/node';

try {
  clock.pin(process.argv[2] ?? 'system');
  console.log(`pinned to ${clock.pinned() ?? 'None'}`);
  clock.unpin();
  console.log(`unpinned: ${clock.pinned() ?? 'None'}`);
} catch (e) {
  console.error(`clock_pin: ${e instanceof CromError ? e.message : String(e)}`);
  process.exitCode = 1;
}
