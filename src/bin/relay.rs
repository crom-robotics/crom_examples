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

//! Reads and publishes in the same step: `ros2 run crom_examples relay`.
//!
//! Twice per second it reads `/chatter` and writes what it heard on `/relay`. It asks
//! for data at most 2.5 s old: start it with a talker, stop the talker, and the step
//! stops running (the cycles are held) until a talker is back. Ctrl-C ends it in order.
//!
//! `crom ps` shows what its cycles are doing while it runs. With a number of
//! milliseconds as argument, every step takes that long: `relay 700` is always late.

use crom::Component;
use example_interfaces::msg;
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    // Pretended work per step, to see what a step that takes too long looks like.
    let work = std::env::args().nth(1).and_then(|ms| ms.parse().ok()).map(Duration::from_millis);
    let mut relay = Component::new("relay")?;
    let mut chatter = relay.connect_in::<msg::String>("/chatter")?;
    let relayed = relay.connect_out::<msg::String>("/relay")?;
    // The contract: the step only runs on data this recent.
    chatter.set_max_age(Some(Duration::from_millis(2500)));

    let mut step = relay.activity("relay", crom::hz(2.0))?;
    let mut previous = 0;
    step.step((chatter, relayed), move |ctx, (chatter, relayed)| {
        let held = ctx.number() - previous - 1;
        previous = ctx.number();
        if held > 0 {
            println!("Cycle {}: fresh data after {held} held cycles", ctx.number());
        }
        let news = chatter.updated()?;
        if let Some(message) = chatter.get()? {
            println!("Cycle {}: heard '{}' ({})", ctx.number(), message.data, if news { "new" } else { "again" });
            relayed.set(&msg::String { data: format!("Relayed: {}", message.data) })?;
        }
        if let Some(work) = work {
            // A stretch with a name: `crom trace` shows it under `/relay:work`.
            let _working = ctx.span("work");
            std::thread::sleep(work);
        }
        Ok(())
    })?;
    let report = crom::run(&[&relay], vec![step], vec![])?.activities.remove(0);
    println!("Stopped: {} steps, {} held cycles, {} late", report.steps, report.held, report.deadline_misses);
    Ok(())
}
