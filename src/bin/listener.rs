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

//! The ROS 2 demo listener, in CROM: `ros2 run crom_examples listener`.
//!
//! Like a callback of ROS 2, its code runs only when a message comes on `/chatter`, and the
//! rest of the time its thread sleeps; but it is a step of CROM: it sees every message that
//! came since its last run, with nothing else running in it, and `crom ps` shows its runs.

use crom::{Component, Schedule};
use example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut listener = Component::new("listener")?;
    let chatter = listener.connect_in::<msg::String>("/chatter")?;
    // No clock: it runs when its input has new data.
    let mut listen = listener.activity("listen", Schedule::on_data())?;
    listen
        .step(chatter, |_, chatter| chatter.drain(|message, _| println!("I heard: [{}]", message.data)).map(|_| ()))?;
    crom::run(&[&listener], vec![listen], vec![])?;
    Ok(())
}
