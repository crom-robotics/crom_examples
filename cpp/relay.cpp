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

// Reads and publishes in the same step: `ros2 run crom_examples relay_cpp`.
//
// Twice per second it reads /chatter and writes what it heard on /relay. It asks for
// data at most 2.5 s old: start it with a talker, stop the talker, and the step stops
// running (the cycles are held) until a talker is back. Ctrl-C ends it in order.
//
// `crom ps` shows what its cycles are doing while it runs. With a number of milliseconds
// as argument, every step takes that long: `relay_cpp 700` is always late.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using crom::example_interfaces::msg::String;
using namespace std::chrono_literals;

class Relay : public crom::Component
{
public:
  explicit Relay(std::chrono::milliseconds work)
  : crom::Component("relay"), work_(work)
  {
    chatter_ = connect_in<String>("/chatter");
    relay_ = connect_out<String>("/relay");
    // The contract: the step only runs on data this recent.
    chatter_.set_max_age(2500ms);
    activity("relay", crom::hz(2.0).inputs(chatter_).outputs(relay_), &Relay::relay);
  }

private:
  void relay(crom::Cycle & cycle)
  {
    const std::uint64_t held = cycle.number() - previous_ - 1;
    previous_ = cycle.number();
    if (held > 0) {
      std::cout << "Cycle " << cycle.number() << ": fresh data after " << held << " held cycles" << std::endl;
    }
    const bool news = chatter_.updated();
    if (const auto * message = chatter_.get()) {
      std::cout << "Cycle " << cycle.number() << ": heard '" << message->data << "' (" <<
        (news ? "new" : "again") << ")" << std::endl;
      String out;
      out.data = "Relayed: " + message->data;
      relay_.set(out);
    }
    if (work_ > 0ms) {
      // A stretch with a name: `crom trace` shows it under `/relay:work`.
      const auto working = cycle.span("work");
      std::this_thread::sleep_for(work_);
    }
  }

  std::chrono::milliseconds work_;
  crom::In<String> chatter_;
  crom::Out<String> relay_;
  std::uint64_t previous_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  // Pretended work per step, to see what a step that takes too long looks like.
  Relay relay(std::chrono::milliseconds(argc > 1 ? std::atol(argv[1]) : 0));
  const auto report = crom::run(relay).activities.at(0);
  std::cout << "Stopped: " << report.steps << " steps, " << report.held << " held cycles, " <<
    report.deadline_misses << " late" << std::endl;
  return 0;
}
