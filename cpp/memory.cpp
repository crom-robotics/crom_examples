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

// How much memory a topic takes, and how it grows, in C++.
//
// Once per second publishes a longer note on two topics. /notes is elastic, the default:
// it starts small and its memory grows when a note does not fit, with nothing lost.
// /notes_fixed is declared fixed with 2 KiB, as real time needs: its memory never
// grows, and a note that does not fit is refused. `crom topic info /notes` says how often
// it grew.

#include <cstddef>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

int main()
{
  using crom::example_interfaces::msg::String;
  try {
    crom::Component component("memory");
    auto notes = component.connect_out<String>("/notes");
    auto fixed = component.connect_out<String>("/notes_fixed", crom::Options::with_capacity(2048).as_fixed());
    crom::Rate rate(1.0);
    String note;
    for (std::size_t count = 1;; ++count) {
      note.data = "note " + std::to_string(count) + ": " + std::string(1500 * count, 'x');
      notes.set(note);
      std::cout << "A note of " << note.data.size() << " characters: /notes has room for " <<
        notes.capacity() << " bytes" << std::endl;
      try {
        fixed.set(note);
        std::cout << "  /notes_fixed took it too" << std::endl;
      } catch (const crom::Error & error) {
        if (error.status() != crom::Status::TooLarge) {
          throw;
        }
        std::cout << "  /notes_fixed refused it: it never grows past " << fixed.capacity() << " bytes" <<
          std::endl;
      }
      rate.sleep();
    }
  } catch (const crom::Error & error) {
    std::cerr << "memory: " << error.what() << std::endl;
    return 1;
  }
}
