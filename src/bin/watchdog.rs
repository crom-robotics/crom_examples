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

//! A watchdog on the deadline: `ros2 run crom_examples watchdog`.
//!
//! A controller at 50 Hz whose step must take less than 10 ms. From its cycle 20 on, one
//! step in two takes 15 ms, as on an overloaded machine. With nothing declared CROM only
//! says it, at most every ten seconds; this one stops after 3 misses in its last 5 cycles:
//!
//!     watchdog         stops when it misses its deadline too often
//!     watchdog warn    only warns, and runs its 60 cycles
//!
//! The other reactions: `Miss::Deactivate` (inactive until activated again, with
//! `crom lifecycle set`) and `Miss::Fault` (the error processing of ROS 2). `crom ps`
//! shows why a component was taken out. `Schedule::on_stale` does the same for an input
//! that keeps being stale.

use crom::{Component, Miss, Schedule, Stop};
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    let warn_only = std::env::args().skip(1).any(|a| a == "warn");
    let mut component = Component::new("watchdog")?;
    let mut schedule = Schedule::hz(50.0).expect("a valid rate").deadline(Duration::from_millis(10)).max_cycles(60);
    if !warn_only {
        schedule = schedule.on_miss(Miss::Stop, 3, 5);
    }
    let report = component.run(schedule, (), |ctx, _| {
        if ctx.cycle() >= 20 && ctx.cycle() % 2 == 0 {
            std::thread::sleep(Duration::from_millis(15));
        }
        Ok(())
    })?;
    let why =
        if report.stop == Stop::DeadlineMissed { "the deadline was missed too often" } else { "its cycles were done" };
    println!("Stopped: {why}, after {} steps ({} late)", report.steps, report.deadline_misses);
    Ok(())
}
