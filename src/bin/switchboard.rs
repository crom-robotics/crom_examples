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

//! A switchboard: points a port of a running component at one topic after another,
//! from outside, as a GUI that rewires a system would (or `crom remap`).
//!
//!     ros2 run crom_examples listener &
//!     ros2 run crom_examples talker --ros-args -r chatter:=/chatter2 &
//!     ros2 run crom_examples switchboard /listener /chatter /chatter2 /chatter
//!
//! The listener hears the talker only while its input points at `/chatter2`. At the end,
//! every port of the component goes back where it was declared.

use crom::remote;
use std::time::Duration;

fn show(domain: &crom::Domain, node: &str) {
    for c in remote::ports(domain).into_iter().filter(|c| c.node == node) {
        for p in &c.ports {
            let way = p.kind.name();
            println!("{node}: {way} {} -> {}", p.declared, p.current);
        }
    }
}

fn main() -> Result<(), crom::Error> {
    crom::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [node, port, topics @ ..] = args.as_slice() else {
        eprintln!("usage: switchboard <component> <port> <topic>...");
        std::process::exit(2);
    };
    let domain = crom::Domain::from_env()?;
    show(&domain, node);
    // The whole plan checked first, where the component runs: nothing changes if any of it
    // could not be done.
    for topic in topics {
        remote::check(&domain, node, &[(port.as_str(), topic.as_str())], None, Duration::from_secs(5))?;
    }
    for topic in topics {
        // All or nothing, and done between two cycles of the component.
        for done in remote::remap(&domain, node, &[(port.as_str(), topic.as_str())], None, Duration::from_secs(5))? {
            println!("{node}: {} {} -> {}", done.port, done.before, done.now);
        }
        std::thread::sleep(Duration::from_secs(1));
    }
    for done in remote::reset(&domain, node, Duration::from_secs(5))? {
        println!("{node}: {} back to {}", done.port, done.now);
    }
    Ok(())
}
