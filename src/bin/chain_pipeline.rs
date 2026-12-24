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

//! Three components in one process, run in a fixed order: `ros2 run crom_examples chain_pipeline`.
//!
//! A sensor publishes a reading, a filter passes it on and a controller works on it, ten
//! times per second. In that order, what the sensor reads in a cycle reaches the
//! controller in that same cycle. With `reverse` they run the other way round, and each
//! one works on what the next one left the cycle before: the reading is two cycles old.
//!
//!     chain_pipeline              sensor, filter, controller
//!     chain_pipeline reverse      controller, filter, sensor
//!     chain_pipeline 20           stop after 20 cycles
//!
//! `crom ps` shows the three components, and `crom trace gantt` their steps in order.

use crom::{Chain, Component, Schedule};
use example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let reverse = arguments.iter().any(|a| a == "reverse");
    let cycles: Option<u64> = arguments.iter().find_map(|a| a.parse().ok());

    let mut sensor = Component::new("sensor")?;
    let mut filter = Component::new("filter")?;
    let mut controller = Component::new("controller")?;
    let mut raw = sensor.connect_out::<msg::String>("/raw")?;
    let mut raw_in = filter.connect_in::<msg::String>("/raw")?;
    let mut filtered = filter.connect_out::<msg::String>("/filtered")?;
    let mut filtered_in = controller.connect_in::<msg::String>("/filtered")?;

    let mut schedule = Schedule::hz(10.0);
    if let Some(cycles) = cycles.filter(|c| *c > 0) {
        schedule = schedule.max_cycles(cycles);
    }
    // A chain: steps of several components, in order, in one thread.
    let mut chain = Chain::new("pipeline", schedule);
    // The steps, in the order they are added. Each reading is the number of its cycle.
    macro_rules! add_sensor {
        () => {
            chain.add(&sensor, &mut raw, |ctx, raw| {
                raw.set(&msg::String { data: ctx.number().to_string().into() }).map(|_| ())
            })?
        };
    }
    macro_rules! add_filter {
        () => {
            chain.add(&filter, (&mut raw_in, &mut filtered), |_, (raw_in, filtered)| {
                if let Some(reading) = raw_in.get()? {
                    filtered.set(reading)?;
                }
                Ok(())
            })?
        };
    }
    macro_rules! add_controller {
        () => {
            chain.add(&controller, &mut filtered_in, |ctx, filtered_in| {
                if let Some(reading) = filtered_in.get()? {
                    let read_in: u64 = reading.data.parse().unwrap_or(0);
                    let age = ctx.number().saturating_sub(read_in);
                    println!("Cycle {}: the controller works on reading {read_in} ({age} cycles old)", ctx.number());
                }
                Ok(())
            })?
        };
    }
    if reverse {
        add_controller!();
        add_filter!();
        add_sensor!();
    } else {
        add_sensor!();
        add_filter!();
        add_controller!();
    }

    let report = chain.run_alone()?;
    println!("Stopped: {} cycles, longest {} us", report.whole.steps, report.whole.max_step.as_micros());
    Ok(())
}
