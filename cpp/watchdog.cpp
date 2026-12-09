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

// A watchdog on the deadline: `ros2 run crom_examples watchdog_cpp`.
//
// A controller at 50 Hz whose step must take less than 10 ms. From its cycle 20 on, one
// step in two takes 15 ms, as on an overloaded machine. With nothing declared CROM only
// says it, at most every ten seconds; this one stops after 3 misses in its last 5 cycles:
//
//     watchdog_cpp         stops when it misses its deadline too often
//     watchdog_cpp warn    only warns, and runs its 60 cycles
//
// The other reactions: crom::Miss::Deactivate (inactive until activated again, with
// `crom lifecycle set`) and crom::Miss::Fault (the error processing of ROS 2). `crom ps`
// shows why a component was taken out. Schedule::on_stale() does the same for an input
// that keeps being stale.

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  using namespace std::chrono_literals;
  const bool warn_only = argc > 1 && std::string(argv[1]) == "warn";
  try {
    crom::Component component("watchdog");
    auto schedule = crom::Schedule::hz(50.0);
    schedule.deadline(10ms).max_cycles(60);
    if (!warn_only) {
      schedule.on_miss(crom::Miss::Stop, 3, 5);
    }
    const auto report = component.run(
      schedule, crom::Inputs(), [](crom::Cycle & cycle) {
        if (cycle.number() >= 20 && cycle.number() % 2 == 0) {
          std::this_thread::sleep_for(15ms);
        }
      });
    const char * why = report.stop == crom::Stop::DeadlineMissed ? "the deadline was missed too often" :
      "its cycles were done";
    std::cout << "Stopped: " << why << ", after " << report.steps << " steps (" << report.deadline_misses <<
      " late)" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "watchdog: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
