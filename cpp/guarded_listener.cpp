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

// A listener that only takes what was signed, in C++ (D-110).
//
// Reads example_interfaces/msg/String from /chatter with Options::integrity: what a writer
// that signs publishes it hears; the rest it refuses as if it had not come, and CROM says so.

#include <iostream>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main()
{
  try {
    crom::Component component("guarded_listener");
    auto chatter = component.connect<crom::example_interfaces::msg::String>(
      "/chatter", crom::Options{}.with_integrity());
    crom::Rate rate(100.0);
    while (true) {
      // Every writer of the topic is heard, even when several publish between two looks.
      chatter.drain(
        [](const crom::example_interfaces::msg::String & message, const crom::SampleInfo &) {
          std::cout << "I heard: [" << message.data << "]" << std::endl;
        });
      rate.sleep();
    }
  } catch (const crom::Error & error) {
    std::cerr << "guarded_listener: " << error.what() << std::endl;
    return 1;
  }
}
