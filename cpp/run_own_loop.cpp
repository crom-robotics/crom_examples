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

// The program's own loop, without a schedule of CROM: `ros2 run crom_examples run_own_loop_cpp`.
//
// For a program that has a loop of its own: it waits for /chatter (wait() sleeps until
// something comes, with no rate to choose) and drains what came. CROM does not schedule it:
// no deadline, no life cycle, nothing in `crom ps` but its ports. The preferred way is an
// activity on its data and crom::run (listener_cpp).
//
//     run_own_loop_cpp        until Ctrl-C
//     run_own_loop_cpp 5      stop after 5 messages

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  using namespace std::chrono_literals;
  using crom::example_interfaces::msg::String;
  const std::uint64_t most = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  crom::Component component("own_loop");
  auto chatter = component.connect_in<String>("/chatter");
  std::uint64_t heard = 0;
  while (crom::ok() && (most == 0 || heard < most)) {
    if (chatter.wait(1s)) {
      chatter.drain(
        [&heard](const String & message, const crom::SampleInfo &) {
          std::cout << "I heard: [" << message.data << "]" << std::endl;
          ++heard;
        });
    }
  }
  return 0;
}
