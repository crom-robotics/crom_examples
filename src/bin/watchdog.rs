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

//! A watchdog on the deadline: `ros2 run crom_examples watchdog`.
//!
//! A controller at 50 Hz whose step must take less than 10 ms. From its cycle 20 on, one
//! step in two takes 15 ms, as on an overloaded machine. With nothing declared CROM only
//! says it, at most every ten seconds; this one stops after 3 misses in its last 5 cycles:
//!
//!     watchdog         stops when it misses its deadline too often
//!     watchdog warn    only warns, and runs its 60 cycles
//!     watchdog stuck   its step 10 never ends: after 0.5 s the process ends with code 70
//!     watchdog daemon  no slow steps; it stops 2 s after the daemon of the domain is gone
//!
//! The other reactions: `Miss::Deactivate` (inactive until activated again, with
//! `crom lifecycle set`) and `Miss::Fault` (the error processing of ROS 2). `crom ps`
//! shows why a component was taken out. `Schedule::on_stale` does the same for an input
//! that keeps being stale.
//!
//! A step that never ends misses no deadline, since the deadline is checked when it ends:
//! a thread of CROM watches the steps instead. With nothing declared it says it after ten
//! times the deadline (at least one second) and `crom ps` shows it stuck; `on_stuck` with
//! `Stuck::Exit` ends the process, for whoever supervises it to start it again.
//!
//! The modes, the restarts and the network are kept by the daemon (`cromd`): without it a
//! cycle goes on, and with nothing declared says it once, when the daemon has been gone
//! for 3 s. `on_daemon_lost` reacts as the others do.

use crom::{Component, Miss, Schedule, Stop, Stuck};
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mode = std::env::args().nth(1).unwrap_or_default();
    let mut component = Component::new("watchdog")?;
    let mut schedule = Schedule::hz(50.0).expect("a valid rate").deadline(Duration::from_millis(10)).max_cycles(60);
    match mode.as_str() {
        "warn" => {}
        "stuck" => schedule = schedule.on_stuck(Duration::from_millis(500), Stuck::Exit),
        "daemon" => schedule = schedule.max_cycles(1500).on_daemon_lost(Miss::Stop, Duration::from_secs(2)),
        _ => schedule = schedule.on_miss(Miss::Stop, 3, 5),
    }
    let (stuck, slow) = (mode == "stuck", mode != "daemon");
    let report = component.run(schedule, (), move |ctx, _| {
        // As a call that never returns.
        while stuck && ctx.cycle() == 10 {
            std::thread::sleep(Duration::from_secs(1));
        }
        if slow && ctx.cycle() >= 20 && ctx.cycle() % 2 == 0 {
            std::thread::sleep(Duration::from_millis(15));
        }
        Ok(())
    })?;
    let why = match report.stop {
        Stop::DeadlineMissed => "the deadline was missed too often",
        Stop::DaemonLost => "the daemon of the domain was gone",
        _ => "its cycles were done",
    };
    println!("Stopped: {why}, after {} steps ({} late)", report.steps, report.deadline_misses);
    Ok(())
}
