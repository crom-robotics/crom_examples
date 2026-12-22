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

//! A stage that runs at once when another one has new data: `ros2 run crom_examples on_new_data`.
//!
//! A sensor looked at a hundred times per second has new data in one cycle of every three.
//! An estimator that would run ten times per second by itself also runs in the very cycle
//! the sensor says it has news, and never more than twenty times per second:
//!
//!     100 Hz (a sequence):   sensor (raises "news"), then estimator (10 Hz, on "news", at most 20 Hz)
//!
//! News that come too soon wait for the first cycle the estimator may run in; a cycle run for
//! the news puts the next one by the clock a whole period away.
//!
//!     on_new_data          until Ctrl-C
//!     on_new_data 100      stop after 100 cycles of the sequence
//!
//! `crom trace stats` shows `/estimator:triggered` and `/estimator:deferred`: the cycles run
//! for the news, and the news that had to wait.

use crom::{Component, Schedule, Sequence};
use std::cell::Cell;
use std::rc::Rc;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let cycles: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let sensor = Component::new("sensor")?;
    let estimator = Component::new("estimator")?;
    // The cycle of the sequence (the sensor runs in all of them), that of the latest data,
    // how many there were, and how many estimates.
    let now = Rc::new(Cell::new(0u64));
    let (latest, news_count, estimates) =
        (Rc::new(Cell::new(0u64)), Rc::new(Cell::new(0u64)), Rc::new(Cell::new(0u64)));

    let mut sequence = Sequence::new();
    let news = sequence.trigger("news");
    let (raiser, data, count, at) = (news.clone(), latest.clone(), news_count.clone(), now.clone());
    sequence
        .add(&sensor, (), move |ctx, ()| {
            at.set(ctx.number());
            if ctx.number() % 3 == 0 {
                data.set(ctx.number());
                count.set(count.get() + 1);
                raiser.raise()?;
            }
            Ok(())
        })?
        .raises(&news);
    let (data, count) = (latest.clone(), estimates.clone());
    sequence
        .add(&estimator, (), move |_, ()| {
            count.set(count.get() + 1);
            println!("Cycle {}: the estimator works on the data of cycle {}", now.get(), data.get());
            Ok(())
        })?
        .hz(10.0)
        .on(&news)
        .at_most(20.0);

    let mut schedule = Schedule::hz(100.0);
    if let Some(cycles) = cycles {
        schedule = schedule.max_cycles(cycles);
    }
    let report = sequence.run(schedule)?;
    println!("Stopped: {} cycles, {} estimates on {} news", report.whole.steps, estimates.get(), news_count.get());
    Ok(())
}
