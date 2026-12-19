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

// The ROS 2 demo talker, as a CROM component in C++.
//
// Writes example_interfaces/msg/String on /chatter once per second. CROM components
// read it through shared memory; ROS 2 nodes, through cromd.

#include <cstdint>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  crom::Component component("talker");
  auto chatter = component.connect_out<crom::example_interfaces::msg::String>("/chatter");
  crom::Rate rate(1.0);
  crom::example_interfaces::msg::String message;
  for (std::uint64_t count = 1; crom::ok(); ++count) {
    message.data = "Hello World: " + std::to_string(count);
    std::cout << "Publishing: '" << message.data << "'" << std::endl;
    chatter.set(message);
    rate.sleep();
  }
}
