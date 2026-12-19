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

//! A component with a fast loop and a slow one: `ros2 run crom_examples two_rates`.
//!
//! A controller that plans five times per second, and commands fifty times per second on
//! what a sensor reads a hundred times per second. CROM makes the threads:
//!
//!     fast, 100 Hz (a loop):     sensor, then controller (its cycles "fast", at 50 Hz)
//!     plan,   5 Hz (an activity of the controller)
//!
//! One life cycle for all of it, driven by the controller: `crom lifecycle set /controller
//! deactivate` stops both, with no step in progress while it happens.
//!
//!     two_rates          until Ctrl-C
//!     two_rates 10       stop after 10 plans
//!
//! `crom ps` shows `/controller`, `/controller:plan`, `/controller:fast` and `/sensor`,
//! each with its rate, and the loop each one runs in.

use crom::{Component, Loop, Schedule, State};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let plans: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let sensor = Component::new("sensor")?;
    let controller = Component::new("controller")?;
    let (readings, commands) = (Arc::new(AtomicU64::new(0)), Arc::new(AtomicU64::new(0)));

    // The fast loop: the sensor reads, then the controller commands on what it read.
    let mut fast = Loop::new("fast", Schedule::hz(100.0).expect("a valid rate"));
    let read = readings.clone();
    fast.add(&sensor, (), move |_, ()| {
        read.fetch_add(1, Ordering::Relaxed);
        Ok(())
    })?;
    // The controller in other cycles than its main ones: half as often as the sensor.
    let commanded = commands.clone();
    fast.add(&controller, (), move |_, ()| {
        commanded.fetch_add(1, Ordering::Relaxed);
        Ok(())
    })?
    .cycle("fast")
    .hz(50.0);

    // The slow part: an activity of the controller.
    let mut plan = controller.activity("plan", Schedule::hz(5.0).expect("a valid rate"))?;
    let (read, commanded) = (readings.clone(), commands.clone());
    plan.step((), move |ctx, ()| {
        println!(
            "Plan {}: {} commands on {} readings so far",
            ctx.cycle(),
            commanded.load(Ordering::Relaxed),
            read.load(Ordering::Relaxed)
        );
        if plans.is_some_and(|plans| ctx.cycle() >= plans) {
            ctx.stop();
        }
        Ok(())
    })?;

    // Both run until one ends (here, plan): the other ends with it.
    let reports = crom::run_all(&controller, State::Active, |_| Ok(()), vec![plan], vec![fast])?;
    println!(
        "Stopped: {} plans, {} commands on {} readings",
        reports.activities[0].steps, reports.loops[0].stages[1].1.steps, reports.loops[0].stages[0].1.steps
    );
    Ok(())
}
