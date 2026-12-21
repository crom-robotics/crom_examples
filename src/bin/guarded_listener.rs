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

//! A listener that only takes what carries its check (D-110).
//!
//! Reads `example_interfaces/msg/String` from `/chatter` with `Options::integrity`: what
//! `checked_talker` writes it hears; what `talker` writes (without a check), or what is damaged on
//! its way, it refuses as if it had not come, and CROM says so on its console, in its
//! black box and in `crom topic info /chatter`.

use crom::{Component, Options, Rate};
use crom_example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut component = Component::new("guarded_listener")?;
    let mut chatter = component.connect_in_with::<msg::String>("/chatter", Options::default().integrity())?;
    let mut rate = Rate::new(100.0);
    while crom::ok() {
        // Every writer of the topic is heard, even when several publish between two looks.
        chatter.drain(|message, _| println!("I heard: [{}]", message.data))?;
        rate.sleep();
    }
    Ok(())
}
