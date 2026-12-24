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

// A step that runs as soon as data comes, also between the cycles of its chain (CROM D-156):
// `ros2 run crom_examples chain_on_data_cpp`.
//
// A lidar (a thread here) publishes /scan every 130 ms, out of step with a chain of 5 Hz.
// The perception runs on a trigger by data on /scan: the chain wakes up for it as soon as a
// scan is published, instead of at its next cycle up to 200 ms later. Each line says how long
// after its publication the perception saw the scan:
//
//     5 Hz (a chain):      perception (on the data of /scan, at most 20 Hz for data)
//
//     chain_on_data_cpp          until Ctrl-C
//     chain_on_data_cpp 10       stop after 10 cycles of the chain

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using crom::example_interfaces::msg::String;

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t cycles = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  const auto start = std::chrono::steady_clock::now();
  const auto micros = [start] {
      return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start).count();
    };
  // The lidar: each scan says when it was published, in microseconds since the start.
  crom::Component lidar("lidar");
  auto scans = lidar.connect_out<String>("/scan");
  std::atomic<bool> done{false};
  std::thread publisher([&] {
      while (!done) {
        std::this_thread::sleep_for(std::chrono::milliseconds(130));
        String message;
        message.data = std::to_string(micros());
        scans.set(message);
      }
    });

  crom::Component perception("perception");
  auto scan = perception.connect_in<String>("/scan");
  auto schedule = crom::Schedule::hz(5.0);
  if (cycles > 0) {
    schedule.max_cycles(cycles);
  }
  // A chain: steps of several components, in order, in one thread.
  crom::Activity chain("perceive", schedule);
  const crom::TopicTrigger data = chain.trigger("scans", {"/scan"});
  chain.add(
    perception, crom::Inputs(scan), [&](crom::Cycle &) {
      if (data.has_new("/scan")) {
        if (auto message = scan.get()) {
          const auto late = micros() - std::stoll(message->data);
          std::cout << "Scan seen " << late / 1000.0 << " ms after it was published" << std::endl;
        }
      }
    }).on(data).at_most(20.0);

  const auto report = chain.run_alone();
  done = true;
  publisher.join();
  std::cout << "Stopped: " << report.whole.steps << " cycles of the chain, " << report.stages[0].steps <<
    " runs of the perception" << std::endl;
  return 0;
}
