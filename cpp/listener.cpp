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

// The ROS 2 demo listener, as a CROM component in C++.
//
// Reads example_interfaces/msg/String from /chatter, whoever writes it: another CROM
// component through shared memory, or a ROS 2 node through cromd.

#include <chrono>
#include <iostream>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component component("listener");
  auto chatter = component.connect_in<crom::example_interfaces::msg::String>("/chatter");
  while (crom::ok()) {
    // Sleeps until something is written: no rate to choose.
    if (chatter.wait(std::chrono::seconds(1))) {
      // Every writer of the topic is heard, even when several publish at once.
      chatter.drain(
        [](const crom::example_interfaces::msg::String & message, const crom::SampleInfo &) {
          std::cout << "I heard: [" << message.data << "]" << std::endl;
        });
    }
  }
}
