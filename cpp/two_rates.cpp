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

// A component with a fast loop and a slow one: `ros2 run crom_examples two_rates_cpp`.
//
// A controller that plans five times per second, and commands fifty times per second on
// what a sensor reads a hundred times per second. CROM makes the threads:
//
//     fast, 100 Hz (a loop):     sensor, then controller (its cycles "fast", at 50 Hz)
//     plan,   5 Hz (an activity of the controller)
//
// One life cycle for all of it, driven by the controller: `crom lifecycle set /controller
// deactivate` stops both, with no step in progress while it happens.
//
//     two_rates_cpp          until Ctrl-C
//     two_rates_cpp 10       stop after 10 plans
//
// `crom ps` shows `/controller`, `/controller:plan`, `/controller:fast` and `/sensor`,
// each with its rate, and the loop each one runs in.

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <iostream>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  const std::uint64_t plans = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  try {
    crom::Component sensor("sensor");
    crom::Component controller("controller");
    std::atomic<std::uint64_t> readings{0}, commands{0};

    // The fast loop: the sensor reads, then the controller commands on what it read.
    crom::Loop fast("fast", crom::Schedule::hz(100.0));
    fast.add(sensor, crom::Inputs(), [&](crom::Cycle &) {++readings;});
    // The controller in other cycles than its main ones: half as often as the sensor.
    fast.add(controller, crom::Inputs(), [&](crom::Cycle &) {++commands;}).cycle("fast").hz(50.0);

    // The slow part: an activity of the controller.
    auto plan = controller.activity("plan", crom::Schedule::hz(5.0));
    plan.step(
      crom::Inputs(), [&](crom::Cycle & cycle) {
        std::cout << "Plan " + std::to_string(cycle.number()) + ": " + std::to_string(commands.load()) +
          " commands on " + std::to_string(readings.load()) + " readings so far\n" << std::flush;
        if (plans > 0 && cycle.number() >= plans) {
          cycle.stop();
        }
      });

    // Both run until one ends (here, plan): the other ends with it.
    const auto reports = crom::run(controller, {&plan}, {&fast});
    std::cout << "Stopped: " << reports.activities[0].steps << " plans, " << reports.loops[0].stages[1].steps <<
      " commands on " << reports.loops[0].stages[0].steps << " readings" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "two_rates: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
