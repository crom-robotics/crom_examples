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

// A dead man's handle, in C++ (Aud-8): `deadman_cpp teleop [orders]` or `deadman_cpp driver`.
//
// The teleop publishes an order on /cmd ten times per second, each good for 300 ms after it
// is published (Options::valid_for); after `orders` of them (default 30) it goes silent, as a
// teleop whose operator let go, but it does not leave. The driver reads /cmd ten times per
// second and declares nothing: past its 300 ms the last order is as none, and it stops.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using String = crom::example_interfaces::msg::String;

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::string role = argc > 1 ? argv[1] : "";
  crom::Rate rate(10.0);
  if (role == "teleop") {
    const std::uint64_t orders = argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 30;
    crom::Component component("teleop");
    auto cmd = component.connect_out<String>(
      "/cmd", crom::Options{}.with_valid_for(std::chrono::milliseconds(300)));
    String order;
    order.data = "forward 0.5";
    for (std::uint64_t sent = 0; crom::ok(); rate.sleep()) {
      if (sent < orders) {
        cmd.set(order);
        if (++sent == orders) {
          std::cout << "Teleop: the operator let go after " << sent << " orders" << std::endl;
        }
      }
    }
  } else if (role == "driver") {
    crom::Component component("driver");
    auto cmd = component.connect_in<String>("/cmd");
    for (; crom::ok(); rate.sleep()) {
      if (const String * order = cmd.get()) {
        std::cout << "Driver: " << order->data << std::endl;
      } else {
        std::cout << "Driver: no valid order, stopped" << std::endl;
      }
    }
  } else {
    std::cerr << "usage: deadman_cpp teleop [orders] | deadman_cpp driver" << std::endl;
    return 2;
  }
}
