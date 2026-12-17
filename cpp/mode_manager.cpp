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

// A program that manages the modes of the system (D-105): `ros2 run crom_examples
// mode_manager_cpp`, beside the rover of `modes.system.yaml`.
//
// The rules of the system only go down: without the lidar, the robot stops in safe_stop
// and stays there. This component brings it back: it reads the mode on /crom/mode and,
// while it is safe_stop, asks for nominal every 3 s and says how it went. Asking never
// waits, inside the step too; the outcome comes in a later step.

#include <iostream>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/std_msgs/msg/string.hpp"

int main()
{
  try {
    crom::Component component("mode_manager");
    // Made before it runs: it has a thread of its own, which sends what the step asks.
    auto modes = component.modes();
    auto mode = component.connect<crom::std_msgs::msg::String>("/crom/mode");
    std::optional<crom::ModeRequest> asked;
    unsigned since = 0;
    std::cout << "Watching the mode of the system" << std::endl;
    component.run(
      crom::Schedule::hz(1.0), crom::Inputs(mode), [&](crom::Cycle & cycle) {
        const auto * said = mode.get();
        const std::string now = said ? said->data : "";
        ++since;
        if (asked) {
          if (const auto outcome = asked->outcome()) {
            if (outcome->reached) {
              std::cout << "Cycle " << cycle.number() << ": back in nominal" << std::endl;
            } else {
              std::cout << "Cycle " << cycle.number() << ": not yet, in " << outcome->now.value_or("") << " (" <<
                outcome->why << ")" << std::endl;
            }
            asked.reset();
          }
        } else if (now == "safe_stop" && since >= 3) {
          std::cout << "Cycle " << cycle.number() << ": in safe_stop, trying nominal" << std::endl;
          // Why, for `crom mode log`.
          asked.emplace(modes.set("nominal", "three cycles in safe_stop"));
          since = 0;
        }
      });
  } catch (const crom::Error & error) {
    std::cerr << "mode_manager: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
