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


// The ROS 2 demo service server, as a CROM component written as a class: `ros2 run crom_examples add_two_ints_server_class_cpp`.
//
// Answers /add_two_ints (example_interfaces/srv/AddTwoInts). Its activity has no clock: it
// runs as soon as it is asked (D-161), and its thread sleeps in between.

#include <cstdint>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/srv/add_two_ints.hpp"

using crom::example_interfaces::srv::AddTwoInts;

class Adder : public crom::Component
{
public:
  Adder()
  : crom::Component("add_two_ints_server")
  {
    service_ = serve<AddTwoInts>("/add_two_ints");
    activity("answer", crom::on_request(service_), &Adder::answer);
    info("Ready to add two ints");
  }

private:
  void answer(crom::Cycle &)
  {
    service_.serve(
      [this](const AddTwoInts::Request & request) {
        info("Incoming request a: " + std::to_string(request.a) + " b: " + std::to_string(request.b));
        AddTwoInts::Response response;
        // Wrapping, as the sum of two 64-bit numbers does everywhere else.
        response.sum = static_cast<std::int64_t>(
          static_cast<std::uint64_t>(request.a) + static_cast<std::uint64_t>(request.b));
        return response;
      });
  }

  crom::Server<AddTwoInts> service_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  Adder adder;
  crom::run(adder);
  return 0;
}
