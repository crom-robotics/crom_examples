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

// One part of a robot whose modes are declared in `modes.system.yaml`:
// `ros2 run crom_examples rover_cpp lidar|camera|pilot|stopper`.
//
// The lidar and the camera publish /scan and /image ten times per second. The pilot drives
// (on /cmd_vel) at max_speed, a parameter; it needs a recent /scan (300 ms at most) and
// uses the camera when there is one. The stopper holds the robot still. None of them knows
// about modes: the daemon activates and deactivates them, and gives the pilot its speed,
// as the mode says (crom mode load modes.system.yaml, then crom mode set degraded, crom
// mode, crom mode log).

#include <chrono>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

namespace
{

using String = crom::example_interfaces::msg::String;
using namespace std::chrono_literals;

// A number as the other languages print it: 1, 0.3.
std::string number(double value)
{
  std::ostringstream text;
  text << value;
  return text.str();
}

String text(const std::string & data)
{
  String message;
  message.data = data;
  return message;
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string part = argc > 1 ? argv[1] : "";
  try {
    const auto schedule = crom::Schedule::hz(10.0);
    if (part == "lidar" || part == "camera") {
      const std::string topic = part == "lidar" ? "/scan" : "/image";
      crom::Component sensor(part);
      auto out = sensor.connect_out<String>(topic);
      std::cout << "The " << part << " publishes " << topic << std::endl;
      sensor.run(
        schedule, crom::Inputs(), [&](crom::Cycle & cycle) {
          out.set(text(part + " " + std::to_string(cycle.number())));
        });
    } else if (part == "pilot") {
      crom::Component pilot("pilot");
      crom::ParamOptions limits;
      limits.description = "How fast to drive, in m/s";
      limits.range = {0.0, 2.0};
      auto max_speed = pilot.param("max_speed", 1.0, limits);
      auto scan = pilot.connect<String>("/scan");
      // No step without a recent scan: driving blind is not an option.
      scan.set_max_age(300ms);
      auto image = pilot.connect<String>("/image");
      auto cmd = pilot.connect_out<String>("/cmd_vel");
      std::optional<std::pair<double, bool>> said;
      pilot.run(
        schedule, crom::Inputs(scan, image), [&](crom::Cycle & cycle) {
          const bool seeing = image.get_fresh(300ms) != nullptr;
          const std::pair<double, bool> now{max_speed.get(), seeing};
          if (said != now) {
            std::cout << "Cycle " << cycle.number() << ": driving at " << number(now.first) << " m/s, " <<
              (seeing ? "with the camera" : "without the camera") << std::endl;
            said = now;
          }
          cmd.set(text("drive " + number(now.first)));
        });
    } else if (part == "stopper") {
      crom::Component stopper("stopper");
      auto cmd = stopper.connect_out<String>("/cmd_vel");
      stopper.run(
        schedule, crom::Inputs(), [&](crom::Cycle & cycle) {
          if (cycle.number() % 10 == 1) {
            std::cout << "Cycle " << cycle.number() << ": holding the robot still" << std::endl;
          }
          cmd.set(text("stop"));
        });
    } else {
      std::cerr << "usage: rover_cpp lidar|camera|pilot|stopper" << std::endl;
      return 2;
    }
  } catch (const crom::Error & error) {
    std::cerr << "rover: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
