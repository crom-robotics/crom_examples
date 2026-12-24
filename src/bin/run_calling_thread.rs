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

//! One activity in the main thread, another in a thread of CROM: `ros2 run crom_examples run_calling_thread`.
//!
//! A viewer whose drawing must happen in the main thread (as a graphics toolkit asks) and a
//! recorder that runs in a thread of CROM: `in_calling_thread()` keeps `draw` in the thread
//! that calls `crom::run`, which also makes the transitions between its steps (D-161).
//!
//!     run_calling_thread        until Ctrl-C
//!     run_calling_thread 20     stop after 20 drawings

use crom::{Component, Schedule};
use std::sync::atomic::{AtomicU64, Ordering};

fn main() -> Result<(), crom::Error> {
    crom::init();
    let drawings: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let main_thread = std::thread::current().id();
    let viewer = Component::new("viewer")?;

    let mut draw = viewer.activity("draw", Schedule::hz(30.0).in_calling_thread())?;
    draw.step((), move |ctx, ()| {
        if ctx.number() % 10 == 0 {
            let place = if std::thread::current().id() == main_thread { "the main thread" } else { "another thread" };
            println!("Draw {} in {place}", ctx.number());
        }
        if drawings.is_some_and(|drawings| ctx.number() >= drawings) {
            ctx.stop();
        }
        Ok(())
    })?;

    let mut record = viewer.activity("record", Schedule::hz(5.0))?;
    let recorded = AtomicU64::new(0);
    record.step((), move |_, ()| {
        let place = if std::thread::current().id() == main_thread { "the main thread" } else { "a thread of CROM" };
        println!("Record {} in {place}", recorded.fetch_add(1, Ordering::Relaxed) + 1);
        Ok(())
    })?;

    let reports = crom::run(&[&viewer], vec![draw, record], vec![])?;
    println!("{} drawings, {} records", reports.activities[0].steps, reports.activities[1].steps);
    Ok(())
}
