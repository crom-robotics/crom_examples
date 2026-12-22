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

// A large state shared by two activities: `ros2 run crom_examples costmap_guard_cpp`.
//
// A costmap of 200 x 200 cells, too large to copy in every cycle as a Shared would. Two
// activities of one component use it in place, each in a thread CROM makes:
//
//     map,      5 Hz:   paints a row of obstacles in every cycle
//     control, 100 Hz:  looks at the cell under the robot (real time if the system allows)
//
// The costmap is a crom::Guarded: it is reached only inside with(), which holds it. If
// control waits for it while map paints, map runs at the priority of control until it lets
// go, so control waits only for the painting, never for anything else. Only map and control
// may use it; nobody writes a mutex.
//
//     costmap_guard_cpp         until Ctrl-C
//     costmap_guard_cpp 10      stop after 10 rows
//
// `crom ps` shows, for each activity, how many times it waited for the costmap, its longest
// wait and the longest it held it. The most it is held is declared (max_hold): `crom check`
// counts it as the blocking of control.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  constexpr std::size_t side = 200;
  const std::uint64_t rows = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  crom::Component base("base");
  auto map = base.activity("map", crom::Schedule::hz(5.0));
  auto control = base.activity("control", crom::Schedule::hz(100.0).realtime(crom::Realtime::IfPermitted));
  // All its memory now; map and control use it, nobody else while they run.
  crom::Guarded<std::vector<std::uint8_t>> costmap("costmap", std::vector<std::uint8_t>(side * side, 0), {&map, &control});
  // Painting a row never takes 1 ms: a longer hold is counted and said.
  costmap.max_hold(std::chrono::milliseconds(1));
  std::atomic<std::uint64_t> checks{0};

  map.step(
    [&](crom::Cycle & cycle) {
      const std::size_t row = (cycle.number() - 1) % side;
      // Inside, only the painting: anything slow goes before or after.
      costmap.with([&](std::vector<std::uint8_t> & cells) {
          std::fill(cells.begin() + row * side, cells.begin() + (row + 1) * side, 100);
        });
      std::cout << "Map " + std::to_string(cycle.number()) + ": row " + std::to_string(row) + " painted, " +
        std::to_string(checks.load()) + " checks so far\n" << std::flush;
      if (rows > 0 && cycle.number() >= rows) {
        cycle.stop();
      }
    });

  control.step(
    [&](crom::Cycle & cycle) {
      const std::size_t row = (cycle.number() / 20) % side;
      // Inside, only what is needed: the cost of one cell, copied out.
      const std::uint8_t cost = costmap.with([&](const std::vector<std::uint8_t> & cells) {return cells[row * side + side / 2];});
      if (cost >= 100 && cycle.number() % 100 == 0) {
        std::cout << "Control " + std::to_string(cycle.number()) + ": obstacle under the robot\n" << std::flush;
      }
      ++checks;
    });

  // Both run until one ends (here, map): the other ends with it.
  const auto reports = crom::run(base, {&map, &control});
  const auto stats = costmap.stats();
  std::cout << "Stopped: " << reports.activities[0].steps << " rows, " << reports.activities[1].steps <<
    " checks; the costmap was used " << stats.uses << " times, waited for " << stats.waits << " times (longest " <<
    std::chrono::duration_cast<std::chrono::microseconds>(stats.max_wait).count() << "us), held over its most " <<
    stats.hold_overruns << " times" << std::endl;
  return 0;
}
