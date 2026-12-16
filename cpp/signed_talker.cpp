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

// A talker that signs what it says, in C++ (D-110).
//
// Writes example_interfaces/msg/String on /chatter once per second, each message signed
// (Options::integrity): a reader that checks takes it, and refuses what is damaged on its
// way or written by someone who does not sign.

#include <cstdint>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main()
{
  try {
    crom::Component component("signed_talker");
    crom::Options options;
    options.integrity = true;
    auto chatter = component.connect_out<crom::example_interfaces::msg::String>("/chatter", options);
    crom::Rate rate(1.0);
    crom::example_interfaces::msg::String message;
    for (std::uint64_t count = 1;; ++count) {
      message.data = "Signed hello: " + std::to_string(count);
      std::cout << "Publishing signed: '" << message.data << "'" << std::endl;
      chatter.set(message);
      rate.sleep();
    }
  } catch (const crom::Error & error) {
    std::cerr << "signed_talker: " << error.what() << std::endl;
    return 1;
  }
}
