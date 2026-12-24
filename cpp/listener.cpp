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

// The ROS 2 demo listener, in CROM: `ros2 run crom_examples listener_cpp`.
//
// Like a callback of ROS 2, its code runs only when a message comes on /chatter, and the rest
// of the time its thread sleeps; but it is a step of CROM: it sees every message that came
// since its last run, with nothing else running in it, and `crom ps` shows its runs.

#include <iostream>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using crom::example_interfaces::msg::String;

class Listener : public crom::Component
{
public:
  Listener()
  : crom::Component("listener")
  {
    chatter_ = connect_in<String>("/chatter");
    // No clock: it runs when /chatter has new data.
    activity("listen", crom::on_new_data(chatter_), &Listener::listen);
  }

private:
  void listen(crom::Cycle &)
  {
    chatter_.drain(
      [](const String & message, const crom::SampleInfo &) {
        std::cout << "I heard: [" << message.data << "]" << std::endl;
      });
  }

  crom::In<String> chatter_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Listener listener;
  crom::run(listener);
  return 0;
}
