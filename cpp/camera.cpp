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

// A camera, in C++: `ros2 run crom_examples camera_cpp`.
//
// Ten times per second publishes a 640x480 color image (900 KiB) on /image. A message this
// large is declared: the capacity of the topic is the image and its header, and it is
// fixed, so that its memory is taken once, at the start, and never grows.
//
//     camera_cpp          until Ctrl-C
//     camera_cpp 30       stop after 30 frames
//
// `crom topic hz /image` and `crom topic info /image` show it; RViz too (Image, /image).

#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>

#include "crom/crom.hpp"
#include "crom/sensor_msgs/msg/image.hpp"

int main(int argc, char ** argv)
{
  using crom::sensor_msgs::msg::Image;
  const std::uint64_t frames = argc > 1 ? std::stoull(argv[1]) : 0;
  constexpr std::uint32_t width = 640;
  constexpr std::uint32_t height = 480;
  try {
    crom::Component component("camera");
    // The pixels and some room for the header.
    const std::size_t pixels = std::size_t{width} * height * 3;
    auto image_out = component.connect_out<Image>("/image", crom::Options::with_capacity(pixels + 1024).as_fixed());
    Image image;
    image.header.frame_id = "camera";
    image.width = width;
    image.height = height;
    image.encoding = "rgb8";
    image.step = width * 3;
    image.data.resize(pixels);
    crom::Rate rate(10.0);
    for (std::uint64_t n = 1; frames == 0 || n <= frames; ++n) {
      // Colors that move a little each frame.
      for (std::size_t i = 0; i < pixels; ++i) {
        image.data[i] = static_cast<std::uint8_t>((i / 3 % width + n * 4) & 0xff);
      }
      image.header.stamp = component.now().to_msg<crom::builtin_interfaces::msg::Time>();
      image_out.set(image);
      if (n % 10 == 0) {
        std::cout << "Frame " << n << ": " << width << "x" << height << " rgb8, " << pixels << " bytes" << std::endl;
      }
      rate.sleep();
    }
  } catch (const crom::Error & error) {
    std::cerr << "camera: " << error.what() << std::endl;
    return 1;
  }
  return 0;
}
