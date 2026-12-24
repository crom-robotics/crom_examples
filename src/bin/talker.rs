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

//! The ROS 2 demo talker, in CROM: `ros2 run crom_examples talker`.
//!
//! Writes `example_interfaces/msg/String` on `/chatter` once per second, in an activity of
//! the component (D-161): a step and when it runs. CROM components read it through shared
//! memory; ROS 2 nodes (`ros2 run demo_nodes_cpp listener`), through cromd.

use crom::Component;
use example_interfaces::msg;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut talker = Component::new("talker")?;
    let chatter = talker.connect_out::<msg::String>("/chatter")?;
    let mut talk = talker.activity("talk", crom::hz(1.0))?;
    let mut count = 0u64;
    talk.step(chatter, move |_, chatter| {
        count += 1;
        let message = msg::String { data: format!("Hello World: {count}") };
        println!("Publishing: '{}'", message.data);
        chatter.set(&message).map(|_| ())
    })?;
    crom::run(&[&talker], vec![talk], vec![])?;
    Ok(())
}
