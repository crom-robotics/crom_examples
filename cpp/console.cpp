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

// A console: what a tool that manages a system does (Crom Manager does it in a browser),
// without being a component itself. It says every parameter of a component with its value,
// takes it through a transition if asked, and says what the audit trail wrote: the change,
// in the name of whoever the console acts for (CROM_ACTOR).
//
//     ros2 run crom_examples run_reconfigure &
//     CROM_ACTOR=console:alice ros2 run crom_examples console_cpp /robot deactivate
//
// Each answer is the JSON text the core gives, as a console passes it to its page.

#include <chrono>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

#include "crom/crom.hpp"

static int console(int argc, char ** argv)
{
  using namespace std::chrono_literals;
  const std::string node = argv[1];
  // The domain of the environment, asked as this program: no component of its own.
  auto manager = crom::system_manager(5s);
  const auto described = manager.system_view("param describe", node).wait(10s);
  if (!described.done) {
    throw std::runtime_error(described.why);
  }
  // Each answer of the core ends its line.
  std::cout << described.told << std::flush;
  if (argc == 3) {
    const std::map<std::string, crom::Transition> transitions = {
      {"configure", crom::Transition::Configure}, {"activate", crom::Transition::Activate},
      {"deactivate", crom::Transition::Deactivate}, {"cleanup", crom::Transition::Cleanup},
      {"shutdown", crom::Transition::Shutdown}};
    const std::string name = argv[2];
    const auto t = transitions.find(name);
    if (t == transitions.end()) {
      throw std::invalid_argument("'" + name + "' is not a transition");
    }
    const auto outcome = manager.transition(node, t->second).wait(10s);
    std::cout << node << " " << name << ": " << (outcome.done ? "done" : "not done (" + outcome.why + ")") << std::endl;
  }
  // Who changed what in the last minute, this console among them.
  std::cout << crom::system_view("audit", "1min") << std::flush;
  return 0;
}

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  if (argc != 2 && argc != 3) {
    std::cerr << "usage: console_cpp <component> [configure|activate|deactivate|cleanup|shutdown]" << std::endl;
    return 2;
  }
  try {
    return console(argc, argv);
  } catch (const std::exception & e) {
    std::cerr << "console: " << e.what() << std::endl;
    return 1;
  }
}
