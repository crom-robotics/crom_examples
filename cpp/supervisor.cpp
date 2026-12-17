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

// A supervisor of other components: `ros2 run crom_examples supervisor_cpp`.
//
// It looks at `relay` without touching it: its life cycle and its cycles (what `crom ps`
// shows) and the rate of its topic `/relay`, measured without subscribing (what `crom top`
// shows). Then it takes it out of work and back, asking without waiting and following how
// it went (what `crom lifecycle set` does). Start `talker` and `relay` first.

#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>
#include <thread>

#include "crom/crom.hpp"

using namespace std::chrono_literals;

int main()
{
  try {
    crom::Component me("supervisor");
    // Until relay runs.
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    crom::ComponentView seen;
    for (;; ) {
      try {
        seen = me.observe("/relay");
        if (seen.state == crom::State::Active) {
          break;
        }
      } catch (const crom::Error &) {
      }
      if (std::chrono::steady_clock::now() > deadline) {
        std::cerr << "supervisor: /relay is not running (start talker and relay first)" << std::endl;
        return 1;
      }
      std::this_thread::sleep_for(100ms);
    }
    const double hz = seen.cycles.empty() ? 0.0 : 1e9 / static_cast<double>(seen.cycles[0].period.count());
    char line[128];
    std::snprintf(line, sizeof line, "/relay: active, %zu cycle(s), the first at %.1f Hz", seen.cycles.size(), hz);
    std::cout << line << std::endl;
    // Its topic, between two looks.
    auto watch = me.topic_watch("/relay");
    watch.look();
    std::this_thread::sleep_for(2s);
    const auto topic = watch.look();
    std::snprintf(line, sizeof line, "/relay (topic): %u writer(s), %.1f per second", topic.writers, topic.hz.value_or(0.0));
    std::cout << line << std::endl;
    // Out of work and back, without waiting; here there is nothing else to do: it waits.
    auto manager = me.manager();
    const auto said = [](const crom::AskedOutcome & a) {return a.done ? std::string("done") : "not done (" + a.why + ")";};
    std::cout << "deactivate: " << said(manager.transition("/relay", crom::Transition::Deactivate).wait(5s)) << std::endl;
    const auto now = me.observe("/relay").state;
    std::cout << "/relay: " << (now == crom::State::Inactive ? "inactive" : "not inactive") << std::endl;
    std::cout << "activate: " << said(manager.transition("/relay", crom::Transition::Activate).wait(5s)) << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "supervisor: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
