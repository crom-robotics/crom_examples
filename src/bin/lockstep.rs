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

//! A simulator that waits for the cycles: `ros2 run crom_examples lockstep`.
//!
//! Ten cycles per second, each step working for 150 ms (or the milliseconds given): more
//! than its period, so in real time it cannot keep up. Each second of the domain's time
//! it says how many cycles ran in it and how long it took on the wall. On the clock of the
//! system, or of a Gazebo that runs freely, cycles are skipped. With the clock pinned to a
//! Gazebo that cromd drives in lockstep (`crom clock pin gazebo empty`), the world waits:
//! all ten run in each second of the simulation, which takes longer on the wall: the
//! 1.5 s of the steps and the second the world takes to move at its own pace.
//!
//!     lockstep             150 ms per step, for 10 s of the domain's time
//!     lockstep 50 20       50 ms per step (it keeps up), for 20 s

use crom::{Component, Schedule};
use std::time::{Duration, Instant};

fn main() -> Result<(), crom::Error> {
    crom::init();
    let numbers: Vec<u64> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let work = Duration::from_millis(numbers.first().copied().unwrap_or(150));
    let seconds = numbers.get(1).copied().unwrap_or(10).max(1) as f64;

    let mut component = Component::new("lockstep")?;
    let schedule = Schedule::hz(10.0).expect("a valid rate");
    // The second of the domain's time being counted, its cycles, and when it began on the wall.
    let (mut begin, mut second, mut cycles, mut wall) = (None::<f64>, -1i64, 0u32, Instant::now());
    let report = component.run(schedule, (), |ctx, _| {
        let now = ctx.now().seconds();
        if ctx.time_reset() {
            println!("The time started again");
            begin = None;
        }
        let start = *begin.get_or_insert_with(|| {
            second = -1;
            now
        });
        if now.floor() as i64 != second {
            // The first second is only part of one: not said.
            if second >= 0 && (second as f64) >= start {
                println!("Second {second}: {cycles} cycles, {:.2} s of wall time", wall.elapsed().as_secs_f64());
            }
            (second, cycles, wall) = (now.floor() as i64, 0, Instant::now());
        }
        cycles += 1;
        std::thread::sleep(work);
        if now - start >= seconds {
            ctx.stop();
        }
        Ok(())
    })?;
    println!("Stopped: {} steps, {} skipped", report.steps, report.skipped);
    Ok(())
}
