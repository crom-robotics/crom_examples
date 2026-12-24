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


// The ROS 2 demo listener, as a CROM component written as a class, woken by its data.
//
// Reads example_interfaces/msg/String from /chatter_1 and /chatter_2, whoever writes them:
// other CROM components through shared memory, or ROS 2 nodes through cromd. Its activity
// has no clock: it runs as soon as a message comes on either topic (D-156, D-161), and its
// thread sleeps in between.
//
//     listener_class_trigger_cpp        until Ctrl-C
//     listener_class_trigger_cpp 4      stop after 4 runs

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
  : crom::Component("listener")
  {
    // Declared empty, connected here (D-160).
    chatter_1_ = connect_in<String>("/chatter_1");
    chatter_2_ = connect_in<String>("/chatter_2");
    auto schedule = crom::on_new_data(chatter_1_, chatter_2_);
    if (runs > 0) {
      schedule.max_cycles(runs);
    }
    activity("listen", schedule, &Listener::listen);
  }

private:
  // Every message that came on both topics since its last run.
  void listen(crom::Cycle &)
  {
    heard(chatter_1_, "/chatter_1");
    heard(chatter_2_, "/chatter_2");
  }

  static void heard(crom::In<String> & input, const std::string & topic)
  {
    input.drain(
      [&topic](const String & message, const crom::SampleInfo &) {
        std::cout << "I heard on " << topic << ": [" << message.data << "]" << std::endl;
      });
  }

  crom::In<String> chatter_1_;
  crom::In<String> chatter_2_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t runs = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  Listener listener(runs);
  std::cout << crom::run(listener) << std::endl;
  return 0;
}
