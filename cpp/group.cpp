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

// Components that live as one: `ros2 run crom_examples group_cpp`.
//
// A robot leads; its base and its arm follow it, each with its own code for the
// transitions. Going up the robot goes first and then the base and the arm; going down,
// the other way round. If one refuses to go up, the ones that went are taken back.
//
// The arm refuses to be activated the first time: it is not calibrated yet. So the
// group starts inactive, and is taken further from outside:
//
//     crom lifecycle set /robot activate
//     crom lifecycle set /robot shutdown

#include <iostream>
#include <string>

#include "crom/crom.hpp"

namespace
{

std::string name_of(crom::Transition transition)
{
  switch (transition) {
    case crom::Transition::Configure: return "configure";
    case crom::Transition::Cleanup: return "cleanup";
    case crom::Transition::Activate: return "activate";
    case crom::Transition::Deactivate: return "deactivate";
    case crom::Transition::Shutdown: return "shutdown";
    case crom::Transition::Error: return "error";
  }
  return "unknown";
}

// The code of a member: it says what it is asked, and accepts.
auto member(const std::string & who)
{
  return [who](crom::Transition transition) {
           std::cout << who << ": " << name_of(transition) << std::endl;
           return true;
         };
}

}  // namespace

int main()
{
  try {
    crom::Component robot("robot");
    crom::Component base("base");
    crom::Component arm("arm");
    base.follow(robot, member("base"));
    bool calibrated = false;
    arm.follow(
      robot, [&calibrated](crom::Transition transition) {
        std::cout << "arm: " << name_of(transition) << std::endl;
        if (transition == crom::Transition::Activate && !calibrated) {
          calibrated = true;
          std::cout << "arm: not calibrated yet: refused (calibrated now)" << std::endl;
          return false;
        }
        return true;
      });

    // Configured by hand; the cycles of the robot try to activate it, and the arm says no.
    robot.transition(crom::Transition::Configure, member("robot"));
    std::cout << "Waiting to be activated: crom lifecycle set /robot activate" << std::endl;
    const auto report = robot.run(
      crom::Schedule::hz(2.0), crom::Inputs(),
      [](crom::Cycle & cycle) {std::cout << "robot: cycle " << cycle.number() << std::endl;},
      member("robot"));
    // Ended another way (Ctrl-C): the group is shut down all the same, in order.
    if (robot.state() != crom::State::Finalized) {
      robot.transition(crom::Transition::Shutdown, member("robot"));
    }
    std::cout << "Stopped: " << report.steps << " cycles" << std::endl;
  } catch (const crom::Error & error) {
    std::cerr << "group: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
