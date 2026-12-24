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

//! Several components in one process, run together: `ros2 run crom_examples run_components`.
//!
//! A camera grabs ten images per second and a detector looks at each one as it comes: two
//! components, each with its activity, given to one `crom::run`. Each keeps its own life
//! cycle (`crom lifecycle set /detector deactivate` stops only the detector), and the run
//! ends when one of them ends.
//!
//!     run_components        until Ctrl-C
//!     run_components 20     stop after 20 images

use crom::{Component, Schedule};
use example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let images: Option<u64> = std::env::args().nth(1).and_then(|n| n.parse().ok()).filter(|n| *n > 0);

    let mut camera = Component::new("camera")?;
    let out = camera.connect_out::<msg::String>("/images")?;
    let schedule = images.map_or(crom::hz(10.0), |n| crom::hz(10.0).max_cycles(n));
    let mut grab = camera.activity("grab", schedule)?;
    grab.step(out, |ctx, out| out.set(&msg::String { data: format!("image {}", ctx.number()) }).map(|_| ()))?;

    let mut detector = Component::new("detector")?;
    let input = detector.connect_in::<msg::String>("/images")?;
    let mut detect = detector.activity("detect", Schedule::on_data())?;
    detect
        .step(input, |_, input| input.drain(|image, _| println!("Detector: looked at {}", image.data)).map(|_| ()))?;

    let reports = crom::run(&[&camera, &detector], vec![grab, detect], vec![])?;
    println!("Stopped: {} images, {} looks", reports.activities[0].steps, reports.activities[1].steps);
    Ok(())
}
