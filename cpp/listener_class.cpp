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

// The ROS 2 demo listener, as a CROM component written as a class, in C++.
//
// Reads example_interfaces/msg/String from /chatter, whoever writes it: another CROM
// component through shared memory, or a ROS 2 node through cromd. No loop of its own:
// CROM runs its step at 10 Hz, and each step handles what arrived since the last one.

#include <iostream>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

class Listener : public crom::Component
{
public:
  Listener()
  : crom::Component("listener")
  {
    chatter_ = connect_in<crom::example_interfaces::msg::String>("/chatter");
  }

  // What each cycle does: every message that came since the last cycle, from every writer.
  void step(crom::Cycle &) override
  {
    chatter_.drain(
      [](const crom::example_interfaces::msg::String & message, const crom::SampleInfo &) {
        std::cout << "I heard: [" << message.data << "]" << std::endl;
      });
  }

  // The inputs whose picture each cycle takes when it begins.
  crom::Inputs inputs() {return crom::Inputs(chatter_);}

private:
  crom::In<crom::example_interfaces::msg::String> chatter_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);

  Listener listener;
  // Until Ctrl-C.
  const auto report = listener.run(crom::hz(10.0), listener.inputs());
  std::cout << report << std::endl;
  return 0;
}
