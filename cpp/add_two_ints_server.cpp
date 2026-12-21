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
// The ROS 2 demo service, served by a CROM component: `ros2 run crom_examples add_two_ints_server_cpp`.
//
// Serves example_interfaces/srv/AddTwoInts on /add_two_ints. There is no callback: a
// hundred times per second the step looks at the requests that arrived and answers them.

#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/srv/add_two_ints.hpp"

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  using crom::example_interfaces::srv::AddTwoInts;
  crom::Component component("add_two_ints_server");
  auto service = component.serve<AddTwoInts>("/add_two_ints");
  component.info("Ready to add two ints");
  while (crom::ok()) {
    // Sleeps until it is asked: no rate to choose.
    if (service.wait(std::chrono::seconds(1))) {
      service.serve(
        [&](const AddTwoInts::Request & request) {
          component.info(
            "Incoming request a: " + std::to_string(request.a) + " b: " + std::to_string(request.b));
          AddTwoInts::Response response;
          // Wrapping, as the sum of two 64-bit numbers does everywhere else.
          response.sum = static_cast<std::int64_t>(
            static_cast<std::uint64_t>(request.a) + static_cast<std::uint64_t>(request.b));
          return response;
        });
    }
  }
  return 0;
}
