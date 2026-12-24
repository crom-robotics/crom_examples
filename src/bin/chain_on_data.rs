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

//! A step that runs as soon as data comes, also between the cycles of its chain (CROM D-156):
//! `ros2 run crom_examples chain_on_data`.
//!
//! A lidar (a thread here) publishes /scan every 130 ms, out of step with a chain of 5 Hz.
//! The perception runs on a trigger by data on /scan: the chain wakes up for it as soon as
//! a scan is published, instead of at its next cycle up to 200 ms later. Each line says how
//! long after its publication the perception saw the scan:
//!
//!     5 Hz (a chain):      perception (on the data of /scan, at most 20 Hz for data)
//!
//!     chain_on_data          until Ctrl-C
//!     chain_on_data 10       stop after 10 cycles of the chain

use crom::{Chain, Component, Schedule};
use example_interfaces::msg;
use std::time::{Duration, Instant};

fn main() -> Result<(), crom::Error> {
    crom::init();
    let cycles: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let start = Instant::now();
    // The lidar: each scan says when it was published, in microseconds since the start.
    let mut lidar = Component::new("lidar")?;
    let mut scans = lidar.connect_out::<msg::String>("/scan")?;
    std::thread::spawn(move || loop {
        std::thread::sleep(Duration::from_millis(130));
        let _ = scans.set(&msg::String { data: start.elapsed().as_micros().to_string() });
    });

    let mut perception = Component::new("perception")?;
    let mut scan = perception.connect_in::<msg::String>("/scan")?;
    let mut schedule = Schedule::hz(5.0);
    if let Some(cycles) = cycles {
        schedule = schedule.max_cycles(cycles);
    }
    // A chain: steps of several components, in order, in one thread.
    let mut chain = Chain::new("perceive", schedule);
    let data = chain.trigger_on("scans", &["/scan"])?;
    let told = data.clone();
    chain
        .add(&perception, &mut scan, move |_, scan| {
            if told.has_new("/scan") {
                if let Some(message) = scan.get()? {
                    let published: u128 = message.data.parse().unwrap_or(0);
                    let late = start.elapsed().as_micros().saturating_sub(published);
                    println!("Scan seen {:.1} ms after it was published", late as f64 / 1000.0);
                }
            }
            Ok(())
        })?
        .on(&data)
        .at_most(20.0);

    let report = chain.run_alone()?;
    let runs = report.stages[0].1.steps;
    println!("Stopped: {} cycles of the chain, {runs} runs of the perception", report.whole.steps);
    Ok(())
}
