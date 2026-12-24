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

// Several components in one process, run together: `ros2 run crom_examples run_components_cpp`.
//
// A camera grabs ten images per second and a detector looks at each one as it comes: two
// components, each with its activity, given to one crom::run. Each keeps its own life
// cycle (`crom lifecycle set /detector deactivate` stops only the detector), and the run
// ends when one of them ends.
//
//     run_components_cpp        until Ctrl-C
//     run_components_cpp 20     stop after 20 images

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/example_interfaces/msg/string.hpp"

using crom::example_interfaces::msg::String;

class Camera : public crom::Component
{
public:
  explicit Camera(std::uint64_t images)
  : crom::Component("camera")
  {
    images_ = connect_out<String>("/images");
    auto schedule = crom::hz(10.0);
    if (images > 0) {
      schedule.max_cycles(images);
    }
    activity("grab", schedule, &Camera::grab);
  }

private:
  void grab(crom::Cycle & cycle)
  {
    String image;
    image.data = "image " + std::to_string(cycle.number());
    images_.set(image);
  }

  crom::Out<String> images_;
};

class Detector : public crom::Component
{
public:
  Detector()
  : crom::Component("detector")
  {
    images_ = connect_in<String>("/images");
    activity("detect", crom::on_new_data(images_), &Detector::detect);
  }

private:
  void detect(crom::Cycle &)
  {
    images_.drain(
      [](const String & image, const crom::SampleInfo &) {
        std::cout << "Detector: looked at " << image.data << std::endl;
      });
  }

  crom::In<String> images_;
};

int main(int argc, char ** argv)
{
  crom::init(argc, argv);
  const std::uint64_t images = argc > 1 && std::atoll(argv[1]) > 0 ? static_cast<std::uint64_t>(std::atoll(argv[1])) : 0;
  Camera camera(images);
  Detector detector;
  const auto reports = crom::run(camera, detector);
  std::cout << "Stopped: " << reports.activities[0].steps << " images, " << reports.activities[1].steps <<
    " looks" << std::endl;
  return 0;
}
