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

//! A component with a life cycle of its own: `ros2 run crom_examples heater`.
//!
//! It starts unconfigured and does nothing until it is told from outside:
//!
//!     crom lifecycle list
//!     crom lifecycle set /heater configure
//!     crom lifecycle set /heater activate
//!     crom lifecycle set /heater deactivate
//!     crom lifecycle set /heater shutdown
//!
//! While it is active it heats, twice per second. It refuses to be cleaned up while it
//! is still hot: the code of a transition can say no.

use crom::{Component, Error, Schedule, State, Transition};
use std::sync::{Arc, Mutex};

// What its steps and its code for the transitions share: one at a time, never both.
struct Heater {
    temperature: f64,
    target: f64,
}

fn main() -> Result<(), Error> {
    crom::init();
    let mut component = Component::new("heater")?;
    // What it has to say goes to the console and to /rosout.
    let mut log = component.logger();
    let heater = Arc::new(Mutex::new(Heater { temperature: 20.0, target: 0.0 }));
    // It waits, unconfigured, to be taken further from outside.
    component.start_in(State::Unconfigured);
    // Its code for the transitions of its life cycle, called with no step in progress.
    let (mut told, state) = (component.logger(), heater.clone());
    component.on_transition(move |transition| {
        let mut heater = state.lock().unwrap();
        match transition {
            Transition::Configure => {
                heater.target = 23.0;
                told.info(&format!("Configured: the target is {:.1} degrees", heater.target));
            }
            Transition::Activate => {
                told.info("Activated: heating");
            }
            Transition::Deactivate => {
                told.info("Deactivated: not heating");
            }
            Transition::Cleanup if heater.temperature > 21.0 => {
                told.warn(&format!("Refusing to clean up: still at {:.1} degrees", heater.temperature));
                return Err(crom::refuse("still hot"));
            }
            Transition::Cleanup => {
                heater.target = 0.0;
                told.info("Cleaned up");
            }
            Transition::Shutdown => {
                told.info("Shutting down");
            }
            // After a fault (see the `watchdog` example): safe again, it may be configured anew.
            Transition::Error => {
                heater.target = 0.0;
                told.error("Fault: not heating");
            }
        }
        Ok(())
    });
    log.info("Waiting to be configured (crom lifecycle set /heater configure)");
    let report = component.run(Schedule::hz(2.0), (), move |ctx, _| {
        let mut heater = heater.lock().unwrap();
        heater.temperature += (heater.target - heater.temperature) * 0.25;
        println!("Cycle {}: {:.1} degrees", ctx.number(), heater.temperature);
        Ok(())
    })?;
    log.info(&format!("Stopped: {} steps", report.steps));
    Ok(())
}
