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

//! One stage of a pipeline whose order is not in the code but in the system file:
//! `ros2 run crom_examples ordered camera|smoother|pilot [cycles]`.
//!
//! The camera stamps a reading, the smoother passes it on and the pilot says how old it is.
//! Each is a plain component in a process of its own, at 10 Hz. Run alone, they wake when
//! they happen to: the pilot works on readings of any age up to two periods. With the order
//! of `ordered.system.yaml` in the domain (`crom schedule set ordered.system.yaml`), each
//! runs in its place of the period of the machine, and the pilot works on the reading of
//! that same period, always as old as the deadlines before it (40 ms here). No code changes.

use crom::msg::ExampleString;
use crom::{Component, Options, Realtime, Schedule};
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let role = arguments.first().map(String::as_str).unwrap_or("");
    let cycles: Option<u64> = arguments.iter().skip(1).find_map(|a| a.parse().ok()).filter(|c| *c > 0);
    // Each stage may take 20 ms (what the order adds up to place them), and its step takes
    // at most 5 ms: in real time on processor 0, crom check proves they fit there.
    let mut schedule = Schedule::hz(10.0)
        .expect("a valid rate")
        .deadline(Duration::from_millis(20))
        .budget(Duration::from_millis(5))
        .realtime(Realtime::IfPermitted)
        .cpu(0);
    if let Some(cycles) = cycles {
        schedule = schedule.max_cycles(cycles);
    }
    match role {
        "camera" => {
            let mut camera = Component::new("camera")?;
            // In real time, what it writes has room for it from the start: 64 bytes.
            let mut raw = camera.connect_out_with::<ExampleString>("/raw", Options::with_capacity(64))?;
            // A reading is the instant it was taken.
            camera.run(schedule, &mut raw, |ctx, raw| {
                raw.set(&ExampleString::new(ctx.now().nanos().to_string())).map(|_| ())
            })?;
        }
        "smoother" => {
            let mut smoother = Component::new("smoother")?;
            let mut raw = smoother.connect_in::<ExampleString>("/raw")?;
            let mut smooth = smoother.connect_out_with::<ExampleString>("/smooth", Options::with_capacity(64))?;
            smoother.run(schedule, (&mut raw, &mut smooth), |_, (raw, smooth)| {
                if let Some(reading) = raw.get()? {
                    smooth.set(reading)?;
                }
                Ok(())
            })?;
        }
        "pilot" => {
            let mut pilot = Component::new("pilot")?;
            let mut smooth = pilot.connect_in::<ExampleString>("/smooth")?;
            pilot.run(schedule, &mut smooth, |ctx, smooth| {
                if let Some(reading) = smooth.get()? {
                    let taken: i64 = reading.data.parse().unwrap_or(0);
                    let age = (ctx.now().nanos() - taken) / 1_000_000;
                    println!("Cycle {}: the pilot works on a reading {age} ms old", ctx.cycle());
                }
                Ok(())
            })?;
        }
        _ => {
            eprintln!("usage: ordered camera|smoother|pilot [cycles]");
            std::process::exit(2);
        }
    }
    Ok(())
}
