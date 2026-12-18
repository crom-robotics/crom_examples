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

// What a tool outside CROM sees of a domain: `ros2 run crom_examples look_around_cpp`.
//
// It asks the core what `crom topic list` and `crom ps` say (D-125), as their `--json`
// says it: the same text, which a JSON library of your choice reads (the types of every
// answer are in @crom/types, answers.ts). Here it is printed as it comes. Start `talker`
// first.

#include <iostream>

#include "crom/crom.hpp"

int main()
{
  try {
    crom::Component me("look_around");
    std::cout << "topic list: " << me.system_view("topic list");
    std::cout << "ps: " << me.system_view("ps");
  } catch (const crom::Error & error) {
    std::cerr << "look_around: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
