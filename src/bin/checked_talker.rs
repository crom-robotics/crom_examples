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

//! A talker that adds a check to what it says (D-110).
//!
//! Publishes `example_interfaces/msg/String` on `/chatter` once per second, each message
//! checked with a CRC of what it is and says (`Options::integrity`). A reader that checks
//! (`guarded_listener`) takes it; what is damaged on its way, or written by someone who
//! adds no check, it refuses. ROS 2 nodes hear it as any topic.

use crom::{Component, Options, Rate};
use crom_example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut component = Component::new("checked_talker")?;
    let mut chatter = component.connect_out_with::<msg::String>("/chatter", Options::default().integrity())?;
    let mut rate = Rate::new(1.0);
    let mut count = 0u64;
    while crom::ok() {
        count += 1;
        let message = msg::String { data: format!("Checked hello: {count}") };
        println!("Publishing checked: '{}'", message.data);
        chatter.set(&message)?;
        rate.sleep();
    }
    Ok(())
}
