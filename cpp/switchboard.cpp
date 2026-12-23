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

// A switchboard: points a port of a running component at one topic after another, from
// outside, as a GUI that rewires a system would (or `crom remap`).
//
//     ros2 run crom_examples listener_cpp &
//     ros2 run crom_examples talker_cpp --ros-args -r chatter:=/chatter2 &
//     ros2 run crom_examples switchboard_cpp /listener /chatter /chatter2 /chatter
//
// The listener hears the talker only while its input points at /chatter2. At the end,
// every port of the component goes back where it was declared.

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  if (argc < 4) {
    std::cerr << "usage: switchboard_cpp <component> <port> <topic>..." << std::endl;
    return 2;
  }
  const std::string node = argv[1], port = argv[2];
  for (const auto & c : crom::remote::ports()) {
    if (c.node == node) {
      for (const auto & p : c.ports) {
        std::cout << node << ": " << p.kind << " " << p.declared << " -> " << p.current << std::endl;
      }
    }
  }
  // The whole plan checked first, where the component runs: nothing changes if any of it
  // could not be done.
  for (int i = 3; i < argc; ++i) {
    crom::remote::check(node, {{port, argv[i]}});
  }
  for (int i = 3; i < argc; ++i) {
    // All or nothing, and done between two cycles of the component.
    for (const auto & done : crom::remote::remap(node, {{port, argv[i]}})) {
      std::cout << node << ": " << done.port << " " << done.before << " -> " << done.now << std::endl;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
  for (const auto & done : crom::remote::reset(node)) {
    std::cout << node << ": " << done.port << " back to " << done.now << std::endl;
  }
  return 0;
}
