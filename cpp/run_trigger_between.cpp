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


// Two activities of one component, the second woken by the first: `ros2 run crom_examples run_trigger_between_cpp`.
//
// A planner plans every 100 ms and, every second plan, raises a trigger of its component;
// the follower has no clock: it runs as soon as the trigger is raised (D-161), in its own
// thread, which sleeps in between.
//
//     run_trigger_between_cpp        until Ctrl-C
//     run_trigger_between_cpp 10     stop after 10 plans

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "crom/crom.hpp"

class Planner : public crom::Component
{
public:
  explicit Planner(std::uint64_t plans)
  : crom::Component("planner"), plans_(plans), path_ready_(trigger("path_ready"))
  {
    activity("plan", crom::hz(10.0).raises(path_ready_), &Planner::plan);
    activity("follow", crom::on(path_ready_), &Planner::follow);
  }

private:
  void plan(crom::Cycle & cycle)
  {
    if (cycle.number() % 2 == 0) {
      std::cout << "Plan " + std::to_string(cycle.number()) + ": a new path\n" << std::flush;
      path_ready_.raise();
    }
    if (plans_ > 0 && cycle.number() >= plans_) {
      cycle.stop();
    }
  }

  void follow(crom::Cycle &)
  {
    std::cout << "Follow: path " + std::to_string(++followed_) + "\n" << std::flush;
  }

  std::uint64_t plans_;
  crom::Trigger path_ready_;
  std::atomic<std::uint64_t> followed_{0};
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t plans = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  Planner planner(plans);
  std::cout << crom::run(planner) << std::endl;
  return 0;
}
