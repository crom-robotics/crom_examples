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

//! A component written as a type whose activities are its own methods:
//! `ros2 run crom_examples inheritance_activities`.
//!
//! Like `inheritance`, with two activities instead of one step, each in a thread CROM
//! makes:
//!
//!     count,  10 Hz:   adds 1 to x
//!     report,  1 Hz:   says x
//!
//! One life cycle for both: `crom lifecycle set /my_crom_node deactivate` stops them.
//!
//!     inheritance_activities        until Ctrl-C
//!     inheritance_activities 5      stop after 5 reports
//!
//! `crom ps` shows `/my_crom_node`, `/my_crom_node:count` and `/my_crom_node:report`.

use crom::{Component, Ctx, Error, Logger, RunReport, Schedule};
use std::sync::atomic::{AtomicU64, Ordering};

struct MyCromNode {
    component: Component,
    // Written by count and read by report, each in its thread: an f64 kept as its bits.
    x: AtomicU64,
    reports: Option<u64>,
}

impl MyCromNode {
    fn new(reports: Option<u64>) -> Result<Self, Error> {
        let component = Component::new("my_crom_node")?;
        Ok(MyCromNode { component, x: AtomicU64::new(1.0_f64.to_bits()), reports })
    }

    fn x(&self) -> f64 {
        f64::from_bits(self.x.load(Ordering::Relaxed))
    }

    // The step of count. Only count writes x: a load and a store are enough.
    fn count(&self, _ctx: &Ctx<'_>) -> Result<(), Error> {
        self.x.store((self.x() + 1.0).to_bits(), Ordering::Relaxed);
        Ok(())
    }

    // The step of report.
    fn report(&self, ctx: &Ctx<'_>, log: &mut Logger) -> Result<(), Error> {
        log.info(&format!("report {}, x = {}", ctx.number(), self.x()));
        if self.reports.is_some_and(|reports| ctx.number() >= reports) {
            ctx.stop();
        }
        Ok(())
    }

    // Both activities, each running a method of this node, until one ends.
    fn run(&mut self) -> Result<Vec<RunReport>, Error> {
        let mut log = self.component.logger();
        let node = &*self;
        let mut count = node.component.activity("count", Schedule::hz(10.0))?;
        count.step((), move |ctx, _| node.count(ctx))?;
        let mut report = node.component.activity("report", Schedule::hz(1.0))?;
        report.step((), move |ctx, _| node.report(ctx, &mut log))?;
        crom::run(&[&node.component], vec![count, report], vec![]).map(|done| done.activities)
    }
}

fn main() -> Result<(), Error> {
    crom::init();
    let reports: Option<u64> = std::env::args().nth(1).and_then(|a| a.parse().ok()).filter(|n| *n > 0);
    let mut node = MyCromNode::new(reports)?;
    let done = node.run()?;
    println!("{} counts, {} reports", done[0].steps, done[1].steps);
    Ok(())
}
