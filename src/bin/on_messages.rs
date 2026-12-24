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

//! Code that runs when a message comes on either of two topics: `ros2 run crom_examples on_messages`.
//!
//! Like two callbacks of ROS 2, but one step of CROM: it runs as soon as `/left` or `/right`
//! has new data, and sees what came on each since its last run. The two never run at the
//! same time, so what they share needs no lock.
//!
//!     on_messages        until Ctrl-C
//!     on_messages 4      stop after 4 runs

use crom::{Component, Schedule};
use example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let runs: Option<u64> = std::env::args().nth(1).and_then(|a| a.parse().ok()).filter(|n| *n > 0);
    let mut listener = Component::new("on_messages")?;
    let left = listener.connect_in::<msg::String>("/left")?;
    let right = listener.connect_in::<msg::String>("/right")?;
    let mut schedule = Schedule::on_data();
    if let Some(runs) = runs {
        schedule = schedule.max_cycles(runs);
    }
    let mut listen = listener.activity("listen", schedule)?;
    let mut count = 0u64;
    listen.step((left, right), move |_, (left, right)| {
        // Only the one that has news gives something.
        for (topic, input) in [("/left", left), ("/right", right)] {
            input.drain(|message, _| {
                count += 1;
                println!("I heard on {topic}: [{}] ({count} so far)", message.data);
            })?;
        }
        Ok(())
    })?;
    crom::run(&[&listener], vec![listen], vec![])?;
    Ok(())
}
