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

//! A camera: 640x480 `rgb8` images, ten per second, on `/image`.
//!
//! A large message on a topic of declared, fixed size: its memory is taken once, when it is
//! connected, and every frame fits in it. The same as `camera.cpp` and `camera.py`.
//! `camera 20` stops after 20 frames.

use crom::{Component, Options, Rate};
use crom_builtin_interfaces::msg::Time;
use crom_sensor_msgs::msg::Image;

const WIDTH: u32 = 640;
const HEIGHT: u32 = 480;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let frames: u64 = std::env::args().nth(1).and_then(|n| n.parse().ok()).unwrap_or(0);
    let mut component = Component::new("camera")?;
    // The pixels and some room for the header.
    let pixels = WIDTH as usize * HEIGHT as usize * 3;
    let mut image_out = component.connect_out_with::<Image>("/image", Options::with_capacity(pixels + 1024).fixed())?;
    let mut image = Image {
        width: WIDTH,
        height: HEIGHT,
        encoding: "rgb8".into(),
        step: WIDTH * 3,
        data: vec![0; pixels],
        ..Image::default()
    };
    image.header.frame_id = "camera".into();
    let mut rate = Rate::new(10.0);
    let mut n = 1u64;
    while frames == 0 || n <= frames {
        // Colors that move a little each frame.
        for (i, pixel) in image.data.iter_mut().enumerate() {
            *pixel = ((i / 3 % WIDTH as usize) as u64 + n * 4) as u8;
        }
        let (sec, nanosec) = component.now().to_msg();
        image.header.stamp = Time { sec, nanosec };
        image_out.set(&image)?;
        if n % 10 == 0 {
            println!("Frame {n}: {WIDTH}x{HEIGHT} rgb8, {pixels} bytes");
        }
        rate.sleep();
        n += 1;
    }
    Ok(())
}
