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

//! A talker whose topic never leaves this machine.
//!
//! Publishes `example_interfaces/msg/String` on `/chatter` once per second, declared
//! local: the components of this machine hear it, ROS 2 nodes and other machines do not,
//! even when they subscribe to `/chatter`. For what must stay here whatever the network
//! does, such as the speed command of a controller. `crom why /chatter` says so.

use crom::{Component, Options, Rate};
use crom_example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut component = Component::new("local_talker")?;
    let mut chatter = component.connect_out_with::<msg::String>("/chatter", Options::default().local())?;
    let mut rate = Rate::new(1.0);
    let mut count = 0u64;
    while crom::ok() {
        count += 1;
        let message = msg::String { data: format!("Hello World: {count}") };
        println!("Publishing here only: '{}'", message.data);
        chatter.set(&message)?;
        rate.sleep();
    }
    Ok(())
}
