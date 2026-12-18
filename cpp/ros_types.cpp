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

// Topics with the message types of ROS 2: `ros2 run crom_examples ros_types_cpp`.
//
// A speed limiter that reads /cmd_vel and writes /cmd_vel_limited, at most 0.5 m/s, with
// geometry_msgs::msg::TwistStamped, the type rosidl generates: code written for ROS 2 keeps
// its types. The port carries the message of CROM with that name (the same type for every
// tool, the same bytes on the wire); the conversion happens at the port, field by field.
// Including crom/ros/geometry_msgs/msg/twist_stamped.hpp is what makes the type usable.
//
//     ros_types_cpp           until Ctrl-C
//     ros_types_cpp 20        stop after 20 cycles

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>

#include "crom/crom.hpp"
#include "crom/ros/geometry_msgs/msg/twist_stamped.hpp"  // ROS 2's type, usable in a port
#include "geometry_msgs/msg/twist_stamped.hpp"

int main(int argc, char ** argv)
{
  using geometry_msgs::msg::TwistStamped;  // ROS 2's type, not crom::geometry_msgs
  constexpr double max_speed = 0.5;
  try {
    crom::Component component("limiter");
    auto cmd = component.connect<TwistStamped>("/cmd_vel");
    auto limited = component.connect_out<TwistStamped>("/cmd_vel_limited");
    auto schedule = crom::Schedule::hz(20.0);
    if (argc > 1) {
      schedule.max_cycles(static_cast<std::uint64_t>(std::atoll(argv[1])));
    }
    std::cout << "Limiting /cmd_vel to " << max_speed << " m/s" << std::endl;
    component.run(
      schedule, crom::Inputs(cmd), [&](crom::Cycle &) {
        if (!cmd.updated()) {
          return;
        }
        TwistStamped order = *cmd.get();
        const double asked = order.twist.linear.x;
        order.twist.linear.x = std::clamp(asked, -max_speed, max_speed);
        limited.set(order);
        std::cout << "Asked " << asked << " m/s, sent " << order.twist.linear.x << " m/s" << std::endl;
      });
  } catch (const crom::Error & error) {
    std::cerr << "ros_types: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
