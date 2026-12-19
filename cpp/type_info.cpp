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

// The message types installed, and the text of one: `ros2 run crom_examples type_info_cpp [TYPE]`.
//
// It asks the core what is installed (JSON, printed as it comes) and the definition of a
// type as ROS 2 bags keep it (D-125), with no package generated for it.

#include <iostream>
#include <string>

#include "crom/crom.hpp"

int main(int argc, char ** argv)
{
  const std::string ros_type = argc > 1 ? argv[1] : "std_msgs/msg/Header";
  try {
    const std::string installed = crom::installed_types();
    std::cout << "installed: " << installed.size() << " bytes of JSON\n";
    std::cout << crom::type_definition(ros_type);
  } catch (const crom::Error & error) {
    std::cerr << "type_info: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
