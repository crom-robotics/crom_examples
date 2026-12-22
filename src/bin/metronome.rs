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

//! How steady a cycle is, with and without real time: `ros2 run crom_examples metronome`.
//!
//! A step that does nothing, a thousand times per second for five seconds, and then how
//! late the cycles started. With `rt` it asks for real-time scheduling:
//!
//!     metronome            ordinary scheduling
//!     metronome rt         real time, if the system allows it
//!     metronome rt 20      the same, for 20 seconds
//!     metronome rt allocate  every step allocates: counted and said
//!
//! Try both while the machine is busy (a compilation, for instance).
//!
//! Its allocations are watched (`crom::rt::Watching`): in real time it also says how many
//! its steps made, which must be none. With `allocate` every step allocates, as a step that
//! must not: they are counted and said while it runs.

use crom::{Component, Realtime, Schedule};

// Every allocation of a real-time step is counted by its cycle (D-139): one line.
#[global_allocator]
static ALLOCATOR: crom::rt::Watching = crom::rt::Watching;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let real_time = arguments.iter().any(|a| a == "rt");
    let allocate = arguments.iter().any(|a| a == "allocate");
    let seconds: u64 = arguments.iter().find_map(|a| a.parse().ok()).unwrap_or(5);

    let mut component = Component::new("metronome")?;
    let schedule = Schedule::hz(1000.0).max_cycles(seconds.max(1) * 1000).realtime(if real_time {
        Realtime::IfPermitted
    } else {
        Realtime::Off
    });
    println!("1000 Hz for {seconds} s...");
    let report = component.run(schedule, (), |_, _| {
        if allocate {
            // What a real-time step must not do.
            drop(std::hint::black_box(vec![0u8; 64]));
        }
        Ok(())
    })?;

    match report.realtime {
        Some(priority) => println!("Real time, priority {priority}"),
        None if real_time => {
            println!("Real time is not allowed here (see `ulimit -r` and `ulimit -l`): ordinary scheduling")
        }
        None => println!("Ordinary scheduling"),
    }
    println!(
        "{} cycles: latest start {} us, longest step {} us, {} late, {} skipped",
        report.steps,
        report.max_late.as_micros(),
        report.max_step.as_micros(),
        report.deadline_misses,
        report.skipped
    );
    if real_time {
        println!("{} allocated in real-time steps", report.allocations);
    }
    Ok(())
}
