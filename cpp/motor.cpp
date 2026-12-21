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

// A motor loop on a schedule, in a program that is not a component: `ros2 run crom_examples motor_cpp`.
//
// A program of yours takes from CROM a schedule, a deadline, real time and `crom ps` for
// some of its code, without making a component: its activities are of the process, which
// CROM sees as the program (`/motor_cpp`) and ROS 2 does not see at all. Nobody writes a
// thread or a lock:
//
//     control, 500 Hz:   drives a (simulated) motor toward the speed last asked, within
//                        2 m/s²; brakes when the last order is older than 0.2 s
//     teleop,   10 Hz:   whoever gives the orders: asks for 0.5 m/s for two seconds,
//                        and then goes silent (a teleop that died)
//     report,   10 Hz:   says what the motor really does
//
// The orders reach the loop through a mailbox, and what the motor does leaves it through
// a shared state: nobody waits. `ros2_with_crom` is this loop inside a ROS 2 node.
//
//     motor_cpp          until Ctrl-C
//     motor_cpp 30       stop after 30 reports (3 s)
//
//     crom ps                                  # /motor_cpp:control at 500 Hz, its deadline, late cycles
//     crom lifecycle set /motor_cpp deactivate # the loop stops, the motor braked

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using crom::example_interfaces::msg::String;
using namespace std::chrono_literals;

// One write per line: the activities print from their own threads.
static void say(const std::string & line)
{
  std::cout << line + "\n" << std::flush;
}

static String text(const std::string & data)
{
  String message;
  message.data = data;
  return message;
}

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
  try {
    // The orders, each once and in order, and the latest state of the motor: their memory
    // is taken now.
    crom::Mailbox<String> orders("orders", 8, text("0.00"), 64);
    crom::Shared<String> state("state", text("0.00"), 64);
    auto sender = orders.sender();
    auto receiver = orders.receiver();
    auto state_writer = state.writer();
    auto state_reader = state.reader();

    // The motor: its speed, in m/s. Only the control loop changes it while it runs.
    double speed = 0.0;

    // The control loop: every 2 ms, done within 1 ms, in real time where it is allowed.
    crom::Activity control(
      "control", crom::Schedule::every(2ms).deadline(1ms).realtime(crom::Realtime::IfPermitted));
    const crom::Duration too_old = 200ms;
    double wanted = 0.0;
    std::optional<crom::Time> asked_at;
    control.step(
      crom::Ports(receiver, state_writer), [&](crom::Cycle & cycle) {
        // The same instant for the whole step.
        const crom::Time now = cycle.now();
        receiver.drain(
          [&](const String & order) {
            wanted = std::atof(order.data.c_str());
            asked_at = now;
          });
        // Never a stale order: without a recent one, brake.
        const bool fresh = asked_at && now - *asked_at < too_old;
        const double target = fresh ? wanted : 0.0;
        const double most = 2.0 * 0.002;
        speed += std::clamp(target - speed, -most, most);
        char figure[16];
        std::snprintf(figure, sizeof(figure), "%.2f", speed);
        state_writer.write().data = figure;
        state_writer.publish();
      });

    // Whoever gives the orders: here, a teleop that dies after two seconds.
    crom::Activity teleop("teleop", crom::Schedule::hz(10.0));
    teleop.step(
      crom::Ports(sender), [&](crom::Cycle & cycle) {
        if (cycle.number() <= 20 && !sender.send(text("0.50"))) {
          say("Teleop: no room for the order");
        }
      });

    // What the motor really does, ten times per second.
    crom::Activity report("report", crom::Schedule::hz(10.0));
    report.step(
      crom::Ports(state_reader), [&](crom::Cycle & cycle) {
        if (const String * now_state = state_reader.get()) {
          say("Report " + std::to_string(cycle.number()) + ": speed " + now_state->data + " m/s");
        }
        if (reports != 0 && cycle.number() >= reports) {
          cycle.stop();
        }
      });

    // The life cycle of the process (`crom lifecycle set /motor_cpp ...`): out of work, braked.
    const auto done = crom::run(
      {&control, &teleop, &report}, crom::State::Active, [&](crom::Transition transition) {
        if (transition == crom::Transition::Deactivate || transition == crom::Transition::Shutdown) {
          speed = 0.0;
        }
        return true;
      });
    say(
      "Stopped: " + std::to_string(done.activities[0].steps) + " control steps, " +
      std::to_string(done.activities[0].deadline_misses) + " late");
  } catch (const std::exception & error) {
    std::cerr << "motor: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
