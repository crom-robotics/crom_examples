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

// A ROS 2 node with a real-time heart: `ros2 run crom_examples ros2_with_crom`.
//
// The ROS 2 part is written as ever: an rclcpp node with its subscription (/cmd_vel), its
// publisher (/motor/velocity) and its parameter (max_accel), seen by every ROS 2 tool.
// What ROS 2 does not give, CROM gives in the same program, without writing a thread and
// without making a component: the activities are of the process (D-124), which CROM sees
// as /ros2_with_crom and ROS 2 does not see at all:
//
//   control, 500 Hz, real time:  drives a (simulated) motor toward the speed asked on
//                                /cmd_vel, within max_accel; brakes when the order is
//                                older than 0.2 s (a teleop that died): never a stale order
//   ros,     100 Hz:             the rclcpp executor, scheduled by CROM as any activity
//   report,   10 Hz:             what the motor really does, on /motor/velocity
//
// The ROS 2 side and the real-time side meet in a crom::Shared: the latest order, written
// by the subscription, read by the control loop; nobody waits, there is no lock.
// crom::from_ros / crom::to_ros convert at that border.
//
//     ros2_with_crom          until Ctrl-C
//     ros2_with_crom 30       stop after 30 reports (3 s)
//
//     ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.5}}}"
//     ros2 topic echo /motor/velocity
//     crom ps                                         # /ros2_with_crom:control at 500 Hz, its deadline, late cycles
//     crom lifecycle set /ros2_with_crom deactivate   # the loop stops, the motor braked

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>

#include "crom/crom.hpp"
#include "crom/ros/geometry_msgs/msg/twist_stamped.hpp"  // the type of CROM, and to_ros / from_ros
#include "geometry_msgs/msg/twist_stamped.hpp"           // the type of ROS 2
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  std::uint64_t reports = 0;
  for (int i = 1; i < argc && reports == 0; ++i) {
    try {
      reports = std::stoull(argv[i]);
    } catch (const std::exception &) {
    }
  }
  // CROM takes Ctrl-C: it stops every activity in order.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  try {
    // The ROS 2 node, as any.
    auto node = std::make_shared<rclcpp::Node>("motor_bridge");
    const double max_accel = node->declare_parameter("max_accel", 2.0);  // m/s²
    auto velocity = node->create_publisher<geometry_msgs::msg::TwistStamped>("/motor/velocity", 10);

    // Where the two meet: the latest order and the latest state of the motor, with their
    // memory taken now.
    crom::Shared<crom::geometry_msgs::msg::TwistStamped> order(
      "order", crom::geometry_msgs::msg::TwistStamped{}, 256);
    crom::Shared<crom::geometry_msgs::msg::TwistStamped> state(
      "state", crom::geometry_msgs::msg::TwistStamped{}, 256);
    auto order_writer = order.writer();
    auto order_reader = order.reader();
    auto state_writer = state.writer();
    auto state_reader = state.reader();

    // What a teleop or a planner asks, stamped when it arrives: its age is ours to judge.
    auto subscription = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [&](const geometry_msgs::msg::TwistStamped & asked) {
        order_writer.write() = crom::from_ros(asked);
        order_writer.write().header.stamp = crom::now().to_msg<crom::builtin_interfaces::msg::Time>();
        order_writer.publish();
      });

    // The motor: its speed, only the control loop touches it while it runs.
    double speed = 0.0;
    std::atomic<bool> braking{false};  // read by report, in another thread
    std::atomic<std::uint64_t> brakes{0};
    const crom::Duration too_old = 200ms;
    const double period = 0.002;

    crom::Activity control(
      "control", crom::Schedule::every(2ms).deadline(1ms).realtime(crom::Realtime::IfPermitted));
    control.step(
      crom::Ports(order_reader, state_writer), [&](crom::Cycle & cycle) {
        const crom::Time now = cycle.now();
        const crom::geometry_msgs::msg::TwistStamped * asked = order_reader.get();
        const bool fresh = asked && now - crom::Time::from_msg(asked->header.stamp) < too_old;
        if (!fresh && !braking && speed != 0.0) {
          ++brakes;
        }
        braking = !fresh;
        const double wanted = fresh ? asked->twist.linear.x : 0.0;
        const double most = max_accel * period;
        speed += std::clamp(wanted - speed, -most, most);
        auto & now_state = state_writer.write();
        now_state.header.stamp = now.to_msg<crom::builtin_interfaces::msg::Time>();
        now_state.twist.linear.x = speed;
        state_writer.publish();
      });

    // ROS 2 itself, scheduled by CROM: its callbacks run in this activity's steps.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    crom::Activity ros("ros", crom::Schedule::hz(100.0));
    ros.step(crom::Ports(order_writer), [&](crom::Cycle &) {executor.spin_some(0ms);});

    crom::Activity report("report", crom::Schedule::hz(10.0));
    report.step(
      crom::Ports(state_reader), [&](crom::Cycle & cycle) {
        if (const crom::geometry_msgs::msg::TwistStamped * now_state = state_reader.get()) {
          velocity->publish(crom::to_ros(*now_state));
          char line[96];
          std::snprintf(
            line, sizeof(line), "Report %llu: speed %.2f m/s%s",
            static_cast<unsigned long long>(cycle.number()), now_state->twist.linear.x,
            braking ? " (no fresh order: braking)" : "");
          std::cout << line + std::string("\n") << std::flush;
        }
        if (reports != 0 && cycle.number() >= reports) {
          cycle.stop();
        }
      });

    // The life cycle of the process (`crom lifecycle set /ros2_with_crom ...`): out of work, braked.
    const auto reports_of = crom::run(
      {&control, &ros, &report}, crom::State::Active, [&](crom::Transition t) {
        if (t == crom::Transition::Deactivate || t == crom::Transition::Shutdown) {
          speed = 0.0;
        }
        return true;
      });
    std::cout << "Stopped: " + std::to_string(reports_of.activities[0].steps) + " control steps, " +
      std::to_string(reports_of.activities[0].deadline_misses) + " late, " + std::to_string(brakes.load()) +
      " brakes\n" << std::flush;
  } catch (const std::exception & error) {
    std::cerr << "ros2_with_crom: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
