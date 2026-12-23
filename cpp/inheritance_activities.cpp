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

// A component written as a class whose activities are its own methods:
// `ros2 run crom_examples inheritance_activities_cpp`.
//
// Like inheritance_cpp, with two activities instead of one step, each in a thread CROM
// makes:
//
//     count,  10 Hz:   adds 1 to x
//     report,  1 Hz:   says x
//
// One life cycle for both: `crom lifecycle set /my_crom_node deactivate` stops them.
//
//     inheritance_activities_cpp        until Ctrl-C
//     inheritance_activities_cpp 5      stop after 5 reports
//
// `crom ps` shows `/my_crom_node`, `/my_crom_node:count` and `/my_crom_node:report`.

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "crom/crom.hpp"

class MyCromNode : public crom::Component
{
public:
  explicit MyCromNode(std::uint64_t reports = 0)
  : crom::Component("my_crom_node"),
    reports_(reports),
    count_(activity("count", crom::Schedule::hz(10.0))),
    report_(activity("report", crom::Schedule::hz(1.0)))
  {
    // The step of each activity is a method of this object.
    count_.step(this, &MyCromNode::count);
    report_.step(this, &MyCromNode::report);
  }

  // What crom::run() runs.
  std::vector<crom::Activity *> activities() {return {&count_, &report_};}

private:
  void count(crom::Cycle &)
  {
    // Only count writes x: a load and a store are enough (C++17 has no += for it).
    x.store(x.load() + 1.0);
  }

  void report(crom::Cycle & cycle)
  {
    info("report " + std::to_string(cycle.number()) + ", x = " + std::to_string(x.load()));
    if (reports_ > 0 && cycle.number() >= reports_) {
      cycle.stop();
    }
  }

  // Written by count and read by report, each in its thread.
  std::atomic<double> x{1.0};
  std::uint64_t reports_;
  crom::Activity count_;
  crom::Activity report_;
};

int main(int argc, char * argv[])
{
  crom::init(argc, argv);
  const std::uint64_t reports = argc > 1 && std::atoll(argv[1]) > 0 ? std::atoll(argv[1]) : 0;

  MyCromNode node(reports);

  // Both run until one ends (here, report): the other ends with it.
  const auto result = crom::run(node, node.activities());
  std::cout << result << std::endl;
  return 0;
}
