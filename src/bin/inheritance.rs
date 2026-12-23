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

//! A component written as a type with its step as a method: `ros2 run crom_examples inheritance`.
//!
//! Rust has no inheritance: the C++ `inheritance_cpp` is here a struct that owns its
//! component and whose method `step` runs at the rate of the schedule, 10 Hz:
//!
//!     inheritance          until Ctrl-C
//!     inheritance 50       stop after 50 cycles

use crom::{Component, Ctx, Error, Logger, RunReport, Schedule};

// What the steps work on, apart from the component that runs them.
struct Counter {
    log: Logger,
    x: f64,
}

impl Counter {
    fn step(&mut self, ctx: &Ctx<'_>) -> Result<(), Error> {
        self.x += 1.0;
        if ctx.number() % 10 == 0 {
            self.log.info(&format!("cycle {}, x = {}", ctx.number(), self.x));
        }
        Ok(())
    }
}

struct MyCromNode {
    component: Component,
    counter: Counter,
}

impl MyCromNode {
    fn new() -> Result<Self, Error> {
        let mut component = Component::new("my_crom_node")?;
        let log = component.logger();
        Ok(MyCromNode { component, counter: Counter { log, x: 1.0 } })
    }

    fn run(&mut self, schedule: Schedule) -> Result<RunReport, Error> {
        let MyCromNode { component, counter } = self;
        component.run(schedule, (), |ctx, _| counter.step(ctx))
    }
}

fn main() -> Result<(), Error> {
    crom::init();
    let cycles: Option<u64> = std::env::args().nth(1).and_then(|a| a.parse().ok()).filter(|n| *n > 0);
    let mut node = MyCromNode::new()?;
    let mut schedule = Schedule::hz(10.0);
    if let Some(cycles) = cycles {
        schedule = schedule.max_cycles(cycles);
    }
    let report = node.run(schedule)?;
    println!("{} steps, {} late", report.steps, report.deadline_misses);
    Ok(())
}
