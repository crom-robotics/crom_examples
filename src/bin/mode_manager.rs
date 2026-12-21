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

//! A program that manages the modes of the system (D-105): `ros2 run crom_examples
//! mode_manager`, beside the rover of `modes.system.yaml`.
//!
//! The rules of the system only go down: without the lidar, the robot stops in
//! `safe_stop` and stays there. This component brings it back: it reads the mode on
//! `/crom/mode` and, while it is `safe_stop`, asks for `nominal` every 3 s and says how it
//! went. Asking never waits, inside the step too; the outcome comes in a later step.

use crom::modes::ModeOutcome;
use crom::{Component, Schedule};
use crom_std_msgs::msg as std_msgs;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut component = Component::new("mode_manager")?;
    // Made before it runs: it has a thread of its own, which sends what the step asks.
    let modes = component.modes()?;
    let mut mode = component.connect_in::<std_msgs::String>("/crom/mode")?;
    let (mut asked, mut since): (Option<crom::modes::ModeRequest>, u32) = (None, 0);
    println!("Watching the mode of the system");
    component.run(Schedule::hz(1.0), &mut mode, |ctx, mode| {
        let now = mode.get()?.map(|m| m.data.clone()).unwrap_or_default();
        since += 1;
        if let Some(request) = &asked {
            if let Some(outcome) = request.outcome()? {
                match outcome {
                    ModeOutcome::Reached => println!("Cycle {}: back in nominal", ctx.number()),
                    ModeOutcome::NotReached { now, why, .. } => {
                        println!("Cycle {}: not yet, in {} ({why})", ctx.number(), now.unwrap_or_default())
                    }
                }
                asked = None;
            }
        } else if now == "safe_stop" && since >= 3 {
            println!("Cycle {}: in safe_stop, trying nominal", ctx.number());
            // Why, for `crom mode log`.
            asked = Some(modes.set_because("nominal", "three cycles in safe_stop"));
            since = 0;
        }
        Ok(())
    })?;
    Ok(())
}
