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

//! The program's own loop, without a schedule of CROM: `ros2 run crom_examples run_own_loop`.
//!
//! For a program that has a loop of its own: it waits for /chatter (`wait` sleeps until
//! something comes, with no rate to choose) and drains what came. CROM does not schedule it:
//! no deadline, no life cycle, nothing in `crom ps` but its ports. The preferred way is an
//! activity on its data and `crom::run` (`listener`).
//!
//!     run_own_loop        until Ctrl-C
//!     run_own_loop 5      stop after 5 messages

use crom::Component;
use example_interfaces::msg;
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let most: u64 = std::env::args().nth(1).and_then(|n| n.parse().ok()).unwrap_or(0);
    let mut component = Component::new("own_loop")?;
    let mut chatter = component.connect_in::<msg::String>("/chatter")?;
    let mut heard = 0;
    while crom::ok() && (most == 0 || heard < most) {
        if chatter.wait(Duration::from_secs(1))? {
            chatter.drain(|message, _| {
                println!("I heard: [{}]", message.data);
                heard += 1;
            })?;
        }
    }
    Ok(())
}
