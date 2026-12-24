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


// One activity in the main thread, another in a thread of CROM: `ros2 run crom_examples run_calling_thread_cpp`.
//
// A viewer whose drawing must happen in the main thread (as a graphics toolkit asks) and a
// recorder that runs in a thread of CROM: in_calling_thread() keeps `draw` in the thread
// that calls crom::run(), which also makes the transitions between its steps (D-161).
//
//     run_calling_thread_cpp        until Ctrl-C
//     run_calling_thread_cpp 20     stop after 20 drawings

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "crom/crom.hpp"

class Viewer : public crom::Component
{
public:
  explicit Viewer(std::uint64_t drawings)
  : crom::Component("viewer"), drawings_(drawings), main_(std::this_thread::get_id())
  {
    activity("draw", crom::hz(30.0).in_calling_thread(), &Viewer::draw);
    activity("record", crom::hz(5.0), &Viewer::record);
  }

private:
  void draw(crom::Cycle & cycle)
  {
    if (cycle.number() % 10 == 0) {
      const char * where = std::this_thread::get_id() == main_ ? "the main thread" : "another thread";
      std::cout << "Draw " + std::to_string(cycle.number()) + " in " + where + "\n" << std::flush;
    }
    if (drawings_ > 0 && cycle.number() >= drawings_) {
      cycle.stop();
    }
  }

  void record(crom::Cycle &)
  {
    const char * where = std::this_thread::get_id() == main_ ? "the main thread" : "a thread of CROM";
    std::cout << "Record " + std::to_string(++recorded_) + " in " + where + "\n" << std::flush;
  }

  std::uint64_t drawings_;
  std::thread::id main_;
  std::atomic<std::uint64_t> recorded_{0};
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t drawings = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  Viewer viewer(drawings);
  std::cout << crom::run(viewer) << std::endl;
  return 0;
}
