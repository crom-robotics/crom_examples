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

// The clock of the domain from a program: `ros2 run crom_examples clock_pin_cpp [PIN]`.
//
// It pins the clock as `crom clock pin` does (`system` by default; `sim`, `gazebo
// [<world>]`), says what it is pinned to, and takes the pin away (D-125). A pin lasts while
// the daemon of the domain lives: start `talker` first.

#include <iostream>
#include <string>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  const std::string which = argc > 1 ? argv[1] : "system";
  try {
    crom::clock::pin(which);
    std::cout << "pinned to " << crom::clock::pinned().value_or("None") << std::endl;
    crom::clock::unpin();
    std::cout << "unpinned: " << crom::clock::pinned().value_or("None") << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "clock_pin: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
