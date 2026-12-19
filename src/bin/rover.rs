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

//! One part of a robot whose modes are declared in `modes.system.yaml`:
//! `ros2 run crom_examples rover lidar|camera|pilot|stopper`.
//!
//! The lidar and the camera publish `/scan` and `/image` ten times per second. The pilot
//! drives (on `/cmd_vel`) at `max_speed`, a parameter; it needs a recent `/scan` (300 ms
//! at most) and uses the camera when there is one. The stopper holds the robot still.
//! None of them knows about modes: the daemon activates and deactivates them, and gives
//! the pilot its speed, as the mode says (`crom mode load modes.system.yaml`, then `crom
//! mode set degraded`, `crom mode`, `crom mode log`).

use crom::msg::ExampleString;
use crom::{Component, ParamOptions, Schedule};
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let part = std::env::args().nth(1).unwrap_or_default();
    let schedule = Schedule::hz(10.0).expect("a valid rate");
    match part.as_str() {
        "lidar" | "camera" => {
            let topic = if part == "lidar" { "/scan" } else { "/image" };
            let mut sensor = Component::new(&part)?;
            let mut out = sensor.connect_out::<ExampleString>(topic)?;
            println!("The {part} publishes {topic}");
            sensor.run(schedule, &mut out, |ctx, out| {
                out.set(&ExampleString::new(format!("{part} {}", ctx.cycle()))).map(|_| ())
            })?;
        }
        "pilot" => {
            let mut pilot = Component::new("pilot")?;
            let limits = ParamOptions::new().description("How fast to drive, in m/s").range(0.0, 2.0);
            let mut max_speed = pilot.param_with("max_speed", 1.0, limits)?;
            let mut scan = pilot.connect_in::<ExampleString>("/scan")?;
            // No step without a recent scan: driving blind is not an option.
            scan.set_max_age(Some(Duration::from_millis(300)));
            let mut image = pilot.connect_in::<ExampleString>("/image")?;
            let mut cmd = pilot.connect_out::<ExampleString>("/cmd_vel")?;
            let mut said = None;
            pilot.run(schedule, (&mut scan, &mut image, &mut cmd), |ctx, (_, image, cmd)| {
                let seeing = image.get_fresh(Duration::from_millis(300))?.is_some();
                let now = (*max_speed.get(), seeing);
                if said != Some(now) {
                    let with = if seeing { "with the camera" } else { "without the camera" };
                    println!("Cycle {}: driving at {} m/s, {with}", ctx.cycle(), now.0);
                    said = Some(now);
                }
                cmd.set(&ExampleString::new(format!("drive {}", now.0))).map(|_| ())
            })?;
        }
        "stopper" => {
            let mut stopper = Component::new("stopper")?;
            let mut cmd = stopper.connect_out::<ExampleString>("/cmd_vel")?;
            stopper.run(schedule, &mut cmd, |ctx, cmd| {
                if ctx.cycle() % 10 == 1 {
                    println!("Cycle {}: holding the robot still", ctx.cycle());
                }
                cmd.set(&ExampleString::new("stop")).map(|_| ())
            })?;
        }
        _ => {
            eprintln!("usage: rover lidar|camera|pilot|stopper");
            std::process::exit(2);
        }
    }
    Ok(())
}
