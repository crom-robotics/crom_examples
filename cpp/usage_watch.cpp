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

// What the system costs, look after look (D-154): each machine, its CROM processes and their
// cycles, as `crom usage --json` says it. A tool that draws charts (Crom Manager's Dashboard)
// reads this with a JSON library of its choice; here each look is printed as it comes.
//
//     ros2 run crom_examples rover lidar &
//     ros2 run crom_examples usage_watch_cpp 3
//
// Rates need two looks: the first says null for them, never zero.

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  int looks = 3;
  try {
    if (argc > 2) {throw std::invalid_argument("too many");}
    if (argc == 2) {looks = std::stoi(argv[1]);}
  } catch (const std::exception &) {
    looks = 0;
  }
  if (looks <= 0) {
    std::cerr << "usage: usage_watch_cpp [looks]\n";
    return 2;
  }
  try {
    // A watch of the domain of the environment: no component of its own.
    auto watch = crom::system_watch();
    for (int look = 0; look < looks; ++look) {
      if (look > 0) {std::this_thread::sleep_for(std::chrono::seconds(1));}
      // Each answer of the core ends its line.
      std::cout << watch.usage() << std::flush;
    }
  } catch (const crom::Error & e) {
    std::cerr << "usage_watch: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
