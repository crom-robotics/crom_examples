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

// A robot that configures itself again without ending its run: `ros2 run crom_examples run_reconfigure_cpp`.
//
// A planner runs in a chain of 100 Hz at the rate its configuration says: the parameter
// `rate`, 5 Hz. After a second the robot finds that it is too slow and asks for a moment
// with no step in progress; in it, it goes down, sets the parameter, and comes up again.
// The chain goes on as it was, and the planner runs at its new rate:
//
//     100 Hz (a chain):  watch (asks for the change in its cycle 100), then plan (at `rate`)
//
//     run_reconfigure_cpp          until Ctrl-C
//     run_reconfigure_cpp 200      stop after 200 cycles of the chain
//
// `crom lifecycle set /robot ...` asked from outside meanwhile waits for the change.

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <iostream>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t cycles = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  crom::Component robot("robot");
  auto rate = robot.param("rate", 5.0);
  // The plans made before the change, and after it.
  std::uint64_t before = 0, after = 0;
  std::atomic<bool> changed{false};

  const auto configure_again = [&] {
      robot.transition(crom::Transition::Deactivate);
      robot.transition(crom::Transition::Cleanup);
      rate.set(20.0);
      robot.transition(crom::Transition::Configure);
      robot.transition(crom::Transition::Activate);
      changed = true;
      std::cout << "Configured again: the planner runs at 20 Hz" << std::endl;
    };

  auto schedule = crom::Schedule::hz(100.0);
  if (cycles > 0) {
    schedule.max_cycles(cycles);
  }
  // A chain: steps of the robot, in order, in one thread.
  crom::Activity rt("rt", schedule);
  rt.add(
    robot, [&](crom::Cycle & cycle) {
      if (cycle.number() == 100) {
        // Never waits: it is done a moment later, with no step in progress.
        robot.when_quiet(configure_again);
      }
    }).cycle("watch");
  // The rate is asked each time the robot becomes active.
  rt.add(robot, [&](crom::Cycle &) {++(changed ? after : before);})
  .cycle("plan").hz([&] {return rate.get();});

  const auto report = crom::run(robot, rt);
  std::cout << "Stopped: " << report.chains[0].whole.steps << " cycles, " << before << " plans before and " << after <<
    " after" << std::endl;
  return 0;
}
