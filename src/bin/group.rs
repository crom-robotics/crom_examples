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

//! Components that live as one: `ros2 run crom_examples group`.
//!
//! A robot leads; its base and its arm follow it, each with its own code for the
//! transitions. Going up the robot goes first and then the base and the arm; going down,
//! the other way round. If one refuses to go up, the ones that went are taken back.
//!
//! The arm refuses to be activated the first time: it is not calibrated yet. So the
//! group starts inactive, and is taken further from outside:
//!
//!     crom lifecycle set /robot activate
//!     crom lifecycle set /robot shutdown

use crom::{Component, Error, Event, Schedule, State, Transition};

// The code of a member: it says what it is asked, and accepts.
fn member(who: &'static str) -> impl FnMut(Transition) -> bool + Send + 'static {
    move |transition| {
        println!("{who}: {}", transition.name());
        true
    }
}

fn main() -> Result<(), Error> {
    crom::init();
    let mut robot = Component::new("robot")?;
    let mut base = Component::new("base")?;
    let mut arm = Component::new("arm")?;
    base.follow_with(&robot, member("base"))?;
    let mut calibrated = false;
    arm.follow_with(&robot, move |transition| {
        println!("arm: {}", transition.name());
        if transition == Transition::Activate && !calibrated {
            calibrated = true;
            println!("arm: not calibrated yet: refused (calibrated now)");
            return false;
        }
        true
    })?;

    // Configured by hand; the cycles of the robot try to activate it, and the arm says no.
    robot.transition_with(Transition::Configure, member("robot"))?;
    println!("Waiting to be activated: crom lifecycle set /robot activate");
    let mut code = member("robot");
    let schedule = Schedule::hz(2.0).expect("a valid rate").managed(true);
    let report = robot.run_managed(schedule, (), |event, _| {
        match event {
            Event::Transition(transition) => {
                code(transition);
            }
            Event::Step(ctx) => println!("robot: cycle {}", ctx.cycle()),
        }
        Ok(())
    })?;
    // Ended another way (Ctrl-C): the group is shut down all the same, in order.
    if robot.state() != State::Finalized {
        robot.transition_with(Transition::Shutdown, member("robot"))?;
    }
    println!("Stopped: {} cycles", report.steps);
    drop((base, arm));
    Ok(())
}
