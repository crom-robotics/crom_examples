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

//! Two activities of one component, the second woken by the first: `ros2 run crom_examples run_trigger_between`.
//!
//! A planner plans every 100 ms and, every second plan, raises a trigger of its component;
//! the follower has no clock: it runs as soon as the trigger is raised (D-161), in its own
//! thread, which sleeps in between.
//!
//!     run_trigger_between        until Ctrl-C
//!     run_trigger_between 10     stop after 10 plans

use crom::{Component, Schedule};
use std::sync::atomic::{AtomicU64, Ordering};

fn main() -> Result<(), crom::Error> {
    crom::init();
    let plans: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let planner = Component::new("planner")?;
    let path_ready = planner.trigger("path_ready")?;

    let mut plan = planner.activity("plan", Schedule::hz(10.0))?;
    plan.raises(&path_ready)?;
    let raised = path_ready.clone();
    plan.step((), move |ctx, ()| {
        if ctx.number() % 2 == 0 {
            println!("Plan {}: a new path", ctx.number());
            raised.raise()?;
        }
        if plans.is_some_and(|plans| ctx.number() >= plans) {
            ctx.stop();
        }
        Ok(())
    })?;

    let mut follow = planner.activity("follow", Schedule::on_triggers())?;
    follow.on(&path_ready)?;
    let followed = AtomicU64::new(0);
    follow.step((), move |_, ()| {
        println!("Follow: path {}", followed.fetch_add(1, Ordering::Relaxed) + 1);
        Ok(())
    })?;

    let reports = crom::run(&[&planner], vec![plan, follow], vec![])?;
    println!("{} plans, {} paths followed", reports.activities[0].steps, reports.activities[1].steps);
    Ok(())
}
