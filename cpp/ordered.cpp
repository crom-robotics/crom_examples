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

// One stage of a pipeline ordered by the system file:
// `ros2 run crom_examples ordered_cpp camera|smoother|pilot [cycles]`.
//
// The camera stamps a reading, the smoother passes it on and the pilot says how old it is.
// Each is a plain component in a process of its own, at 10 Hz. Run alone, they wake when
// they happen to: the pilot works on readings of any age up to two periods. With the order
// of `ordered.system.yaml` in the domain (`crom schedule set ordered.system.yaml`), each
// runs in its place of the period of the machine, and the pilot works on the reading of
// that same period, always as old as the deadlines before it (40 ms here). No code changes.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main(int argc, char ** argv)
{
  using crom::example_interfaces::msg::String;
  using namespace std::chrono_literals;
  const std::string role = argc > 1 ? argv[1] : "";
  const long long cycles = argc > 2 ? std::atoll(argv[2]) : 0;
  // Each stage may take 20 ms (what the order adds up to place them), and its step takes
  // at most 5 ms: in real time on processor 0, crom check proves they fit there.
  auto schedule =
    crom::Schedule::hz(10.0).deadline(20ms).budget(5ms).realtime(crom::Realtime::IfPermitted).cpu(0);
  if (cycles > 0) {
    schedule.max_cycles(static_cast<std::uint64_t>(cycles));
  }
  try {
    if (role == "camera") {
      crom::Component camera("camera");
      // In real time, what it writes has room for it from the start: 64 bytes.
      auto raw = camera.connect_out<String>("/raw", crom::Options::with_capacity(64));
      // A reading is the instant it was taken.
      camera.run(
        schedule, crom::Inputs(), [&](crom::Cycle & cycle) {
          String reading;
          reading.data = std::to_string(cycle.now().nanoseconds());
          raw.set(reading);
        });
    } else if (role == "smoother") {
      crom::Component smoother("smoother");
      auto raw = smoother.connect<String>("/raw");
      auto smooth = smoother.connect_out<String>("/smooth", crom::Options::with_capacity(64));
      smoother.run(
        schedule, crom::Inputs(raw), [&](crom::Cycle &) {
          if (const auto * reading = raw.get()) {
            smooth.set(*reading);
          }
        });
    } else if (role == "pilot") {
      crom::Component pilot("pilot");
      auto smooth = pilot.connect<String>("/smooth");
      pilot.run(
        schedule, crom::Inputs(smooth), [&](crom::Cycle & cycle) {
          if (const auto * reading = smooth.get()) {
            const long long age = (cycle.now().nanoseconds() - std::stoll(reading->data)) / 1000000;
            std::cout << "Cycle " << cycle.number() << ": the pilot works on a reading " << age << " ms old" <<
              std::endl;
          }
        });
    } else {
      std::cerr << "usage: ordered_cpp camera|smoother|pilot [cycles]" << std::endl;
      return 2;
    }
  } catch (const crom::Error & error) {
    std::cerr << "ordered: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
