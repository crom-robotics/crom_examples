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

//! A motor loop on a schedule, in a program that is not a component: `ros2 run crom_examples motor`.
//!
//! A program of yours takes from CROM a schedule, a deadline, real time and `crom ps` for
//! some of its code, without making a component: its activities are of the process, which
//! CROM sees as the program (`/motor`) and ROS 2 does not see at all. Nobody writes a
//! thread or a lock:
//!
//!     control, 500 Hz:   drives a (simulated) motor toward the speed last asked, within
//!                        2 m/s²; brakes when the last order is older than 0.2 s
//!     teleop,   10 Hz:   whoever gives the orders: asks for 0.5 m/s for two seconds,
//!                        and then goes silent (a teleop that died)
//!     report,   10 Hz:   says what the motor really does
//!
//! The orders reach the loop through a mailbox, and what the motor does leaves it through
//! a shared state: nobody waits. `ros2_with_crom` is this loop inside a ROS 2 node.
//!
//!     motor          until Ctrl-C
//!     motor 30       stop after 30 reports (3 s)
//!
//!     crom ps                              # /motor:control at 500 Hz, its deadline, late cycles
//!     crom lifecycle set /motor deactivate # the loop stops, the motor braked

use crom::msg::ExampleString;
use crom::{Mailbox, Realtime, Schedule, Shared, State, Transition};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let reports: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    // The component of the process: made the first time it is asked for.
    let me = crom::process::component()?;

    // The orders, each once and in order, and the latest state of the motor: their memory
    // is taken now.
    let orders = Mailbox::with_size("orders", 8, ExampleString::new("0.00"), 64)?;
    let state = Shared::with_capacity("state", ExampleString::new("0.00"), 64)?;

    // The motor: its speed, in m/s. Only the control loop changes it while it runs.
    let speed = Arc::new(AtomicU64::new(0f64.to_bits()));

    // The control loop: every 2 ms, done within 1 ms, in real time where it is allowed.
    let every = Schedule::every(Duration::from_millis(2)).expect("a valid period");
    let mut control =
        me.activity("control", every.deadline(Duration::from_millis(1)).realtime(Realtime::IfPermitted))?;
    let motor = speed.clone();
    let too_old = crom::Duration::from_millis(200);
    let mut wanted = 0.0;
    let mut asked_at = None;
    control.step((orders.receiver()?, state.writer()?), move |ctx, (orders, state)| {
        // The same instant for the whole step.
        let now = ctx.now();
        orders.drain(|order| {
            wanted = order.data.parse().unwrap_or(0.0);
            asked_at = Some(now);
        })?;
        // Never a stale order: without a recent one, brake.
        let fresh = asked_at.is_some_and(|at| now - at < too_old);
        let target = if fresh { wanted } else { 0.0 };
        let most = 2.0 * 0.002;
        let before = f64::from_bits(motor.load(Ordering::Relaxed));
        let after = before + (target - before).clamp(-most, most);
        motor.store(after.to_bits(), Ordering::Relaxed);
        state.write().data = format!("{after:.2}");
        state.publish()?;
        Ok(())
    })?;

    // Whoever gives the orders: here, a teleop that dies after two seconds.
    let mut teleop = me.activity("teleop", Schedule::hz(10.0).expect("a valid rate"))?;
    teleop.step(orders.sender(), |ctx, orders| {
        if ctx.cycle() <= 20 && !orders.send(&ExampleString::new("0.50"))? {
            println!("Teleop: no room for the order");
        }
        Ok(())
    })?;

    // What the motor really does, ten times per second.
    let mut report = me.activity("report", Schedule::hz(10.0).expect("a valid rate"))?;
    report.step(state.reader()?, move |ctx, state| {
        if let Some(now_state) = state.get()? {
            println!("Report {}: speed {} m/s", ctx.cycle(), now_state.data);
        }
        if reports.is_some_and(|reports| ctx.cycle() >= reports) {
            ctx.stop();
        }
        Ok(())
    })?;

    // The life cycle of the process (`crom lifecycle set /motor ...`): out of work, braked.
    let braked = speed.clone();
    let done = crom::run_managed(
        me,
        State::Active,
        move |transition| {
            if matches!(transition, Transition::Deactivate | Transition::Shutdown) {
                braked.store(0f64.to_bits(), Ordering::Relaxed);
            }
            Ok(())
        },
        vec![control, teleop, report],
    )?;
    println!("Stopped: {} control steps, {} late", done[0].steps, done[0].deadline_misses);
    Ok(())
}
