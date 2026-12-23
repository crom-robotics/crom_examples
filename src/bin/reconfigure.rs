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

//! A robot that configures itself again without ending its run: `ros2 run crom_examples reconfigure`.
//!
//! A planner runs in a loop of 100 Hz at the rate its configuration says: the parameter
//! `rate`, 5 Hz. After a second the robot finds that it is too slow and asks for a moment
//! with no step in progress; in it, it goes down, sets the parameter, and comes up again.
//! The loop goes on as it was, and the planner runs at its new rate:
//!
//!     100 Hz (a loop):   watch (asks for the change in its cycle 100), then plan (at `rate`)
//!
//!     reconfigure          until Ctrl-C
//!     reconfigure 200      stop after 200 cycles of the loop
//!
//! `crom lifecycle set /robot ...` asked from outside meanwhile waits for the change.

use crom::{Component, Loop, Schedule, State, Transition};
use std::sync::atomic::{AtomicU64, Ordering::SeqCst};
use std::sync::{Arc, Mutex};

fn main() -> Result<(), crom::Error> {
    crom::init();
    let cycles: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let mut robot = Component::new("robot")?;
    let rate = Arc::new(Mutex::new(robot.param("rate", 5.0)?));
    let robot = Arc::new(robot);
    // The plans made before the change, and after it.
    let plans = Arc::new([AtomicU64::new(0), AtomicU64::new(0)]);
    let changed = Arc::new(AtomicU64::new(0));

    let mut schedule = Schedule::hz(100.0);
    if let Some(cycles) = cycles {
        schedule = schedule.max_cycles(cycles);
    }
    let mut rt = Loop::new("rt", schedule);
    let (asking, setting, done) = (robot.clone(), rate.clone(), changed.clone());
    rt.add(&robot, (), move |ctx, ()| {
        if ctx.number() == 100 {
            let (robot, rate, done) = (asking.clone(), setting.clone(), done.clone());
            // Never waits: it is done a moment later, with no step in progress.
            asking.when_quiet(move || {
                robot.transition(Transition::Deactivate)?;
                robot.transition(Transition::Cleanup)?;
                rate.lock().unwrap_or_else(|e| e.into_inner()).set(20.0)?;
                robot.transition(Transition::Configure)?;
                robot.transition(Transition::Activate)?;
                done.store(1, SeqCst);
                println!("Configured again: the planner runs at 20 Hz");
                Ok(())
            });
        }
        Ok(())
    })?
    .cycle("watch");
    let counted = plans.clone();
    rt.add(&robot, (), move |_, ()| {
        counted[changed.load(SeqCst) as usize].fetch_add(1, SeqCst);
        Ok(())
    })?
    .cycle("plan")
    // Asked each time the robot becomes active.
    .hz_from(move || *rate.lock().unwrap_or_else(|e| e.into_inner()).get());

    let report = crom::run_all(&*robot, State::Active, |_| Ok(()), vec![], vec![rt])?;
    println!(
        "Stopped: {} cycles, {} plans before and {} after",
        report.loops[0].whole.steps,
        plans[0].load(SeqCst),
        plans[1].load(SeqCst)
    );
    Ok(())
}
