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


// The ROS 2 demo talker, as a CROM component written as a class: `ros2 run crom_examples talker_class_cpp`.
//
// Writes example_interfaces/msg/String on /chatter once per second, in an activity of the
// component (D-161): a method and when it runs. CROM components read it through shared
// memory; ROS 2 nodes, through cromd.

#include <cstdint>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using crom::example_interfaces::msg::String;

class Talker : public crom::Component
{
public:
  Talker()
  : crom::Component("talker")
  {
    chatter_ = connect_out<String>("/chatter");
    activity("talk", crom::hz(1.0), &Talker::talk);
  }

private:
  void talk(crom::Cycle &)
  {
    message_.data = "Hello World: " + std::to_string(++count_);
    std::cout << "Publishing: '" << message_.data << "'" << std::endl;
    chatter_.set(message_);
  }

  crom::Out<String> chatter_;
  String message_;
  std::uint64_t count_ = 0;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Talker talker;
  crom::run(talker);
  return 0;
}
