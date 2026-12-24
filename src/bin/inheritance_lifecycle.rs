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

//! A component written as a type with code for its life cycle:
//! `ros2 run crom_examples inheritance_lifecycle`.
//!
//! The same as `inheritance`, and `on_transition` starts x again from 0.0 each time the
//! component becomes active. It starts active; to see it again:
//!
//!     crom lifecycle set /my_crom_node deactivate
//!     crom lifecycle set /my_crom_node activate
//!
//!     inheritance_lifecycle          until Ctrl-C
//!     inheritance_lifecycle 50       stop after 50 cycles
//!
//! The transitions run in the thread of the steps, between two of them: x needs no lock.

use crom::{Component, Ctx, Error, Logger, RunReport, Schedule, Transition};
use std::sync::{Arc, Mutex};

// What the steps and the transitions work on, apart from the component that runs them.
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

    fn on_transition(&mut self, transition: Transition) -> Result<(), Error> {
        if transition == Transition::Activate {
            self.x = 0.0;
            self.log.info("active: x = 0.0");
        }
        Ok(())
    }
}

struct MyCromNode {
    component: Component,
    // Its step and its code for the transitions share it, one at a time.
    counter: Arc<Mutex<Counter>>,
}

impl MyCromNode {
    fn new() -> Result<Self, Error> {
        let mut component = Component::new("my_crom_node")?;
        let log = component.logger();
        Ok(MyCromNode { component, counter: Arc::new(Mutex::new(Counter { log, x: 1.0 })) })
    }

    fn run(&mut self, schedule: Schedule) -> Result<RunReport, Error> {
        let counter = self.counter.clone();
        self.component.on_transition(move |transition| counter.lock().unwrap().on_transition(transition));
        let counter = self.counter.clone();
        self.component.run(schedule, (), move |ctx, _| counter.lock().unwrap().step(ctx))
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
