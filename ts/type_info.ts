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

// The message types installed, and the text of one: `ros2 run crom_examples type_info_ts [TYPE]`.
//
// It asks the core what is installed and the definition of a type as ROS 2 bags keep it
// (D-125), with no package generated for it: what a recorder or a bridge needs.

import { CromError, installedTypes, typeDefinition } from '@crom/node';

try {
  const rosType = process.argv[2] ?? 'std_msgs/msg/Header';
  const installed = installedTypes();
  console.log(`${installed.interfaces.length} interfaces, ${installed.types.length} types installed`);
  console.log(typeDefinition(rosType).trimEnd());
} catch (e) {
  console.error(`type_info: ${e instanceof CromError ? e.message : String(e)}`);
  process.exitCode = 1;
}
