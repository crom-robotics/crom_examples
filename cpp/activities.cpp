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

// A component with two activities: `ros2 run crom_examples activities_cpp`.
//
// A wheel base that commands its motors every 2 ms and plans every 100 ms. Each activity
// runs in a thread CROM makes; nobody writes a thread, a lock or a barrier:
//
//     control, 500 Hz:   writes /wheels/command (only this activity may), at the speed
//                        plan last decided, and brakes when it is told to
//     plan,     10 Hz:   decides the speed (a shared state) and, once, says "brake"
//                        (a mailbox)
//
// One life cycle for both: `crom lifecycle set /base deactivate` stops them, with no step
// of either in progress while it happens, and `activate` starts them again.
//
//     activities_cpp         until Ctrl-C
//     activities_cpp 10      stop after 10 plans
//
// `crom ps` shows `/base`, `/base:control` and `/base:plan`, each with its rate.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using String = crom::example_interfaces::msg::String;

// One write per line: the two activities print from their own threads.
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
  std::uint64_t plans = 0;
  for (int i = 1; i < argc && plans == 0; ++i) {
    try {
      plans = std::stoull(argv[i]);
    } catch (const std::exception &) {
    }
  }
  try {
    crom::Component base("base");
    auto motors = base.connect_out<String>("/wheels/command");
    // What plan decides and control applies: the latest wins, nobody waits. Its memory is
    // taken now: room for a text of up to 64 bytes.
    crom::Shared<String> speed("speed", text("0.0"), 64);
    // What plan tells control once: each notice arrives once, in order.
    crom::Mailbox<String> notices("notices", 4, text("brake"));
    auto speed_writer = speed.writer();
    auto speed_reader = speed.reader();
    auto sender = notices.sender();
    auto receiver = notices.receiver();
    std::atomic<std::uint64_t> commands{0};

    auto control = base.activity("control", crom::Schedule::every(std::chrono::milliseconds(2)));
    // What goes with the step is this activity's from now on.
    control.step(
      crom::Ports(motors, speed_reader, receiver), [&](crom::Cycle & cycle) {
        receiver.drain(
          [&](const String & notice) {
            say("Control: " + notice.data + " at command " + std::to_string(cycle.number()));
          });
        // The same speed for the whole step, whatever plan decides meanwhile.
        const String * at = speed_reader.get();
        motors.set(text("command " + std::to_string(cycle.number()) + " at speed " + (at ? at->data : "0.0")));
        ++commands;
      });

    auto plan = base.activity("plan", crom::Schedule::hz(10.0));
    plan.step(
      crom::Ports(speed_writer, sender), [&](crom::Cycle & cycle) {
        char decided[32];
        std::snprintf(decided, sizeof(decided), "%.1f", static_cast<double>(cycle.number()) / 10.0);
        speed_writer.write().data = decided;
        speed_writer.publish();
        if (cycle.number() == 3 && !sender.send(text("brake"))) {
          say("Plan: no room for the notice");
        }
        say("Plan " + std::to_string(cycle.number()) + ": " + std::to_string(commands.load()) + " commands so far");
        if (plans != 0 && cycle.number() >= plans) {
          cycle.stop();
        }
      });

    // Both run until one ends (here, plan): the other ends with it.
    const auto reports = crom::run(base, {&control, &plan});
    say(
      "Stopped: " + std::to_string(reports.activities[1].steps) + " plans, " +
      std::to_string(reports.activities[0].steps) + " commands");
  } catch (const crom::Error & error) {
    std::cerr << "activities: " << error.what() << std::endl;
    return 1;
  }
}
