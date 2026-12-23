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

// A component written as a class with code for its life cycle (D-157):
// `ros2 run crom_examples inheritance_lifecycle_cpp`.
//
// The same as inheritance_cpp, and on_transition() starts x again from 0.0 each time the
// component becomes active. It starts active; to see it again:
//
//     crom lifecycle set /my_crom_node deactivate
//     crom lifecycle set /my_crom_node activate
//
//     inheritance_lifecycle_cpp          until Ctrl-C
//     inheritance_lifecycle_cpp 50       stop after 50 cycles
//
// on_transition() runs in the thread of the steps, between two of them: x needs no lock.

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "crom/crom.hpp"

class MyCromNode : public crom::Component
{
public:
  MyCromNode()
  : crom::Component("my_crom_node")
  {
  }

  void step(crom::Cycle & cycle) override
  {
    x += 1.0;
    if (cycle.number() % 10 == 0) {
      info("cycle " + std::to_string(cycle.number()) + ", x = " + std::to_string(x));
    }
  }

  bool on_transition(crom::Transition transition) override
  {
    if (transition == crom::Transition::Activate) {
      x = 0.0;
      info("active: x = 0.0");
    }
    return true;
  }

private:
  double x = 1.0;
};

int main(int argc, char * argv[])
{
  crom::init(argc, argv);
  const std::uint64_t cycles = argc > 1 && std::atoll(argv[1]) > 0 ? std::atoll(argv[1]) : 0;

  MyCromNode node;
  auto schedule = crom::Schedule::hz(10.0);
  if (cycles > 0) {
    schedule.max_cycles(cycles);
  }

  const auto report = node.run(schedule);
  std::cout << report << std::endl;
  return 0;
}
