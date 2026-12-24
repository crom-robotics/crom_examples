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
//! A large state shared by two activities: `ros2 run crom_examples costmap_guard`.
//!
//! A costmap of 200 x 200 cells, too large to copy in every cycle as a `Shared` would.
//! Two activities of one component use it in place, each in a thread CROM makes:
//!
//!     map,      5 Hz:   paints a row of obstacles in every cycle
//!     control, 100 Hz:  looks at the cell under the robot (real time if the system allows)
//!
//! The costmap is a `Guarded`: it is reached only inside `with`, which holds it. If
//! control waits for it while map paints, map runs at the priority of control until it
//! lets go, so control waits only for the painting, never for anything else. Only map and
//! control may use it; nobody writes a lock.
//!
//!     costmap_guard         until Ctrl-C
//!     costmap_guard 10      stop after 10 rows
//!
//! `crom ps` shows, for each activity, how many times it waited for the costmap, its
//! longest wait and the longest it held it. The most it is held is declared (`max_hold`):
//! `crom check` counts it as the blocking of control.

use crom::{Component, Guarded, Realtime, Schedule};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

const SIDE: usize = 200;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let rows: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let base = Component::new("base")?;
    let mut map = base.activity("map", Schedule::hz(5.0))?;
    let control_schedule = Schedule::hz(100.0).realtime(Realtime::IfPermitted);
    let mut control = base.activity("control", control_schedule)?;
    // All its memory now; map and control use it, nobody else while they run.
    let costmap = Guarded::new("costmap", vec![0u8; SIDE * SIDE], &[map.owner(), control.owner()])?;
    // Painting a row takes microseconds: 1 ms is the most anybody holds it. `crom check`
    // counts it as what control may wait; a longer hold is counted and said as it runs.
    costmap.max_hold(Duration::from_millis(1))?;
    let checks = Arc::new(AtomicU64::new(0));

    let (painted, seen) = (costmap.clone(), checks.clone());
    map.step((), move |ctx, ()| {
        let row = (ctx.number() as usize - 1) % SIDE;
        // Inside, only the painting: anything slow goes before or after.
        painted.with(|cells| cells[row * SIDE..(row + 1) * SIDE].fill(100))?;
        println!("Map {}: row {row} painted, {} checks so far", ctx.number(), seen.load(Ordering::Relaxed));
        if rows.is_some_and(|rows| ctx.number() >= rows) {
            ctx.stop();
        }
        Ok(())
    })?;

    let (looked, counted) = (costmap.clone(), checks.clone());
    control.step((), move |ctx, ()| {
        let row = (ctx.number() as usize / 20) % SIDE;
        // Inside, only what is needed: the cost of one cell, copied out.
        let cost = looked.with(|cells| cells[row * SIDE + SIDE / 2])?;
        if cost >= 100 && ctx.number() % 100 == 0 {
            println!("Control {}: obstacle under the robot", ctx.number());
        }
        counted.fetch_add(1, Ordering::Relaxed);
        Ok(())
    })?;

    // Both run until one ends (here, map): the other ends with it.
    let reports = crom::run(&[&base], vec![map, control], vec![])?.activities;
    let stats = costmap.stats();
    println!(
        "Stopped: {} rows, {} checks; the costmap was used {} times, waited for {} times (longest {:?}), held \
         over its most {} times",
        reports[0].steps,
        reports[1].steps,
        stats.uses,
        stats.waits,
        Duration::from_micros(u64::try_from(stats.max_wait.as_micros()).unwrap_or(u64::MAX)),
        stats.hold_overruns
    );
    Ok(())
}
