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

// A simulator that waits for the cycles: `ros2 run crom_examples lockstep_cpp`.
//
// Ten cycles per second, each step working for 150 ms (or the milliseconds given): more
// than its period, so in real time it cannot keep up. Each second of the domain's time
// it says how many cycles ran in it and how long it took on the wall. On the clock of the
// system, or of a Gazebo that runs freely, cycles are skipped. With the clock pinned to a
// Gazebo that cromd drives in lockstep (`crom clock pin gazebo empty`), the world waits:
// all ten run in each second of the simulation, which takes longer on the wall: the
// 1.5 s of the steps and the second the world takes to move at its own pace.
//
//     lockstep_cpp             150 ms per step, for 10 s of the domain's time
//     lockstep_cpp 50 20       50 ms per step (it keeps up), for 20 s

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <thread>
#include <vector>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  std::vector<long long> numbers;
  for (int i = 1; i < argc; ++i) {
    char * end = nullptr;
    const long long value = std::strtoll(argv[i], &end, 10);
    if (end != argv[i] && *end == '\0') {
      numbers.push_back(value);
    }
  }
  const auto work = std::chrono::milliseconds(numbers.size() > 0 ? numbers[0] : 150);
  const double seconds = static_cast<double>(numbers.size() > 1 && numbers[1] > 0 ? numbers[1] : 10);
  try {
    crom::Component component("lockstep");
    // The second of the domain's time being counted, its cycles, and when it began on the wall.
    std::optional<double> begin;
    std::int64_t second = -1;
    unsigned cycles = 0;
    auto wall = std::chrono::steady_clock::now();
    const auto report = component.run(
      crom::Schedule::hz(10.0), crom::Inputs(), [&](crom::Cycle & cycle) {
        const double now = cycle.now().seconds();
        if (cycle.time_reset()) {
          std::cout << "The time started again" << std::endl;
          begin.reset();
        }
        if (!begin) {
          begin = now;
          second = -1;
        }
        const auto whole = static_cast<std::int64_t>(std::floor(now));
        if (whole != second) {
          // The first second is only part of one: not said.
          if (second >= 0 && static_cast<double>(second) >= *begin) {
            const std::chrono::duration<double> took = std::chrono::steady_clock::now() - wall;
            std::printf("Second %lld: %u cycles, %.2f s of wall time\n", static_cast<long long>(second), cycles,
              took.count());
            std::fflush(stdout);
          }
          second = whole;
          cycles = 0;
          wall = std::chrono::steady_clock::now();
        }
        ++cycles;
        std::this_thread::sleep_for(work);
        if (now - *begin >= seconds) {
          cycle.stop();
        }
      });
    std::cout << "Stopped: " << report.steps << " steps, " << report.skipped << " skipped" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "lockstep: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
