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

//! A component with two activities: `ros2 run crom_examples activities`.
//!
//! A wheel base that commands its motors every 2 ms and plans every 100 ms. Each activity
//! runs in a thread CROM makes; nobody writes a thread, a lock or a barrier:
//!
//!     control, 500 Hz:   writes /wheels/command (only this activity may)
//!     plan,     10 Hz:   says how it goes
//!
//! One life cycle for both: `crom lifecycle set /base deactivate` stops them, with no step
//! of either in progress while it happens, and `activate` starts them again.
//!
//!     activities         until Ctrl-C
//!     activities 10      stop after 10 plans
//!
//! `crom ps` shows `/base`, `/base:control` and `/base:plan`, each with its rate.

use crom::msg::ExampleString;
use crom::{Component, Schedule};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    let plans: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let mut base = Component::new("base")?;
    let motors = base.connect_out::<ExampleString>("/wheels/command")?;
    let commands = Arc::new(AtomicU64::new(0));

    let mut control = base.activity("control", Schedule::every(Duration::from_millis(2)).expect("a valid period"))?;
    let counted = commands.clone();
    // The output goes with the step: it is this activity's from now on.
    control.step(motors, move |ctx, motors| {
        motors.set(&ExampleString::new(format!("command {}", ctx.cycle())))?;
        counted.fetch_add(1, Ordering::Relaxed);
        Ok(())
    })?;

    let mut plan = base.activity("plan", Schedule::hz(10.0).expect("a valid rate"))?;
    let seen = commands.clone();
    plan.step((), move |ctx, ()| {
        println!("Plan {}: {} commands so far", ctx.cycle(), seen.load(Ordering::Relaxed));
        if plans.is_some_and(|plans| ctx.cycle() >= plans) {
            ctx.stop();
        }
        Ok(())
    })?;

    // Both run until one ends (here, plan): the other ends with it.
    let reports = crom::run(&base, vec![control, plan])?;
    println!("Stopped: {} plans, {} commands", reports[1].steps, reports[0].steps);
    Ok(())
}
