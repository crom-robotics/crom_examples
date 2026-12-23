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

// A component that keeps an eye on the domain from its step: `ros2 run crom_examples lookout_cpp`.
//
// Looking at a domain may take a while (the other machines are asked too), and a step never
// waits. So a step asks for the view once a second, and a later one takes it when it came:
//
//     50 Hz:   ask what `crom topic list` says, or take the answer; say what changed
//
//     lookout_cpp          until Ctrl-C
//     lookout_cpp 200      stop after 200 cycles
//
// Start and stop `talker` meanwhile.

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t cycles = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  crom::Component me("lookout");
  auto manager = me.manager();
  std::optional<crom::AskedRequest> asked;
  std::string seen;

  auto schedule = crom::Schedule::hz(50.0);
  if (cycles > 0) {
    schedule.max_cycles(cycles);
  }
  me.run(
    schedule, [&](crom::Cycle & cycle) {
      if (!asked && cycle.number() % 50 == 1) {
        asked = manager.system_view("topic list");
      }
      // Nothing yet: a later step looks again.
      const auto outcome = asked ? asked->outcome() : std::nullopt;
      if (!outcome) {
        return;
      }
      asked.reset();
      if (!outcome->done) {
        std::cout << "not seen: " << outcome->why << std::endl;
      } else if (outcome->told != seen) {
        // JSON, for the library of your choice; here, as it comes.
        seen = outcome->told;
        std::cout << "topics: " << seen << std::flush;
      }
    });
  return 0;
}
