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

// Code that runs when a message comes on either of two topics: `ros2 run crom_examples on_messages_cpp`.
//
// Like two callbacks of ROS 2, but one step of CROM: it runs as soon as /left or /right has
// new data, and sees what came on each since its last run. The two never run at the same
// time, so what they share needs no lock.
//
//     on_messages_cpp        until Ctrl-C
//     on_messages_cpp 4      stop after 4 runs

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using crom::example_interfaces::msg::String;

class Listener : public crom::Component
{
public:
  explicit Listener(std::uint64_t runs)
  : crom::Component("on_messages")
  {
    left_ = connect_in<String>("/left");
    right_ = connect_in<String>("/right");
    auto schedule = crom::on_new_data(left_, right_);
    if (runs > 0) {
      schedule.max_cycles(runs);
    }
    activity("listen", schedule, &Listener::listen);
  }

private:
  void listen(crom::Cycle &)
  {
    // Only the one that has news gives something.
    left_.drain([this](const String & message, const crom::SampleInfo &) {heard("/left", message);});
    right_.drain([this](const String & message, const crom::SampleInfo &) {heard("/right", message);});
  }

  void heard(const std::string & topic, const String & message)
  {
    ++count_;
    std::cout << "I heard on " << topic << ": [" << message.data << "] (" << count_ << " so far)" << std::endl;
  }

  crom::In<String> left_;
  crom::In<String> right_;
  std::uint64_t count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t runs = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  Listener listener(runs);
  crom::run(listener);
  return 0;
}
