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

// A stage that runs at once when another one has new data: `ros2 run crom_examples on_new_data_cpp`.
//
// A sensor looked at a hundred times per second has new data in one cycle of every three.
// An estimator that would run ten times per second by itself also runs in the very cycle
// the sensor says it has news, and never more than twenty times per second:
//
//     100 Hz (a chain):      sensor (raises "news"), then estimator (10 Hz, on "news", at most 20 Hz)
//
// News that come too soon wait for the first cycle the estimator may run in; a cycle run for
// the news puts the next one by the clock a whole period away.
//
//     on_new_data_cpp          until Ctrl-C
//     on_new_data_cpp 100      stop after 100 cycles of the chain
//
// `crom trace stats` shows `/estimator:triggered` and `/estimator:deferred`: the cycles run
// for the news, and the news that had to wait.

#include <cstdint>
#include <cstdlib>
#include <iostream>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t cycles = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  crom::Component sensor("sensor");
  crom::Component estimator("estimator");
  // The cycle of the chain (the sensor runs in all of them), that of the latest data,
  // how many there were, and how many estimates.
  std::uint64_t now = 0, latest = 0, news_count = 0, estimates = 0;

  auto schedule = crom::Schedule::hz(100.0);
  if (cycles > 0) {
    schedule.max_cycles(cycles);
  }
  // A chain: steps of several components, in order, in one thread.
  crom::Activity chain("estimate", schedule);
  auto news = chain.trigger("news");
  chain.add(
    sensor, [&](crom::Cycle & cycle) {
      now = cycle.number();
      if (cycle.number() % 3 == 0) {
        latest = cycle.number();
        ++news_count;
        news.raise();
      }
    }).raises(news);
  chain.add(
    estimator, [&](crom::Cycle &) {
      ++estimates;
      std::cout << "Cycle " << now << ": the estimator works on the data of cycle " << latest << std::endl;
    }).hz(10.0).on(news).at_most(20.0);

  const auto report = crom::run(chain).chains.at(0);
  std::cout << "Stopped: " << report.whole.steps << " cycles, " << estimates << " estimates on " << news_count <<
    " news" << std::endl;
  return 0;
}
