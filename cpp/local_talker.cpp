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

// A talker whose topic never leaves this machine, in C++.
//
// Writes example_interfaces/msg/String on /chatter once per second, declared local: the
// components of this machine hear it, ROS 2 nodes and other machines do not, even when
// they subscribe to /chatter. `crom why /chatter` says so.

#include <cstdint>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main()
{
  try {
    crom::Component component("local_talker");
    crom::Options options;
    options.local = true;
    auto chatter = component.connect_out<crom::example_interfaces::msg::String>("/chatter", options);
    crom::Rate rate(1.0);
    crom::example_interfaces::msg::String message;
    for (std::uint64_t count = 1;; ++count) {
      message.data = "Hello World: " + std::to_string(count);
      std::cout << "Publishing here only: '" << message.data << "'" << std::endl;
      chatter.set(message);
      rate.sleep();
    }
  } catch (const crom::Error & error) {
    std::cerr << "local_talker: " << error.what() << std::endl;
    return 1;
  }
}
