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
//!     control, 500 Hz:   writes /wheels/command (only this activity may), at the speed
//!                        plan last decided, and brakes when it is told to
//!     plan,     10 Hz:   decides the speed (a shared state) and, once, says "brake"
//!                        (a mailbox)
//!
//! One life cycle for both: `crom lifecycle set /base deactivate` stops them, with no step
//! of either in progress while it happens, and `activate` starts them again.
//!
//!     activities         until Ctrl-C
//!     activities 10      stop after 10 plans
//!
//! `crom ps` shows `/base`, `/base:control` and `/base:plan`, each with its rate.

use crom::{Component, Mailbox, Schedule, Shared};
use example_interfaces::msg;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let plans: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let mut base = Component::new("base")?;
    let motors = base.connect_out::<msg::String>("/wheels/command")?;
    // What plan decides and control applies: the latest wins, nobody waits. Its memory is
    // taken now: room for a text of up to 64 bytes.
    let speed = Shared::with_capacity("speed", msg::String { data: "0.0".into() }, 64)?;
    // What plan tells control once: each notice arrives once, in order.
    let notices = Mailbox::with_size("notices", 4, msg::String { data: "brake".into() }, 64)?;
    let commands = Arc::new(AtomicU64::new(0));

    let mut control = base.activity("control", Schedule::every(Duration::from_millis(2)))?;
    let counted = commands.clone();
    // What goes with the step is this activity's from now on.
    control.step((motors, speed.reader()?, notices.receiver()?), move |ctx, (motors, speed, notices)| {
        notices.drain(|notice| println!("Control: {} at command {}", notice.data, ctx.number()))?;
        // The same speed for the whole step, whatever plan decides meanwhile.
        let at = speed.get()?.map_or("0.0", |s| s.data.as_str());
        motors.set(&msg::String { data: format!("command {} at speed {at}", ctx.number()) })?;
        counted.fetch_add(1, Ordering::Relaxed);
        Ok(())
    })?;

    let mut plan = base.activity("plan", Schedule::hz(10.0))?;
    let seen = commands.clone();
    plan.step((speed.writer()?, notices.sender()), move |ctx, (speed, notices)| {
        speed.write().data = format!("{:.1}", ctx.number() as f64 / 10.0);
        speed.publish()?;
        if ctx.number() == 3 && !notices.send(&msg::String { data: "brake".into() })? {
            println!("Plan: no room for the notice");
        }
        println!("Plan {}: {} commands so far", ctx.number(), seen.load(Ordering::Relaxed));
        if plans.is_some_and(|plans| ctx.number() >= plans) {
            ctx.stop();
        }
        Ok(())
    })?;

    // Both run until one ends (here, plan): the other ends with it.
    let reports = crom::run(&[&base], vec![control, plan], vec![])?.activities;
    println!("Stopped: {} plans, {} commands", reports[1].steps, reports[0].steps);
    Ok(())
}
