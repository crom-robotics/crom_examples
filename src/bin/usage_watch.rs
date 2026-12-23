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

//! What the system costs, look after look (D-154): each machine, its CROM processes and their
//! cycles, as `crom usage --json` says it. A tool that draws charts (Crom Manager's Dashboard)
//! reads this; here each look is printed as the JSON line the core gives.
//!
//!     ros2 run crom_examples rover lidar &
//!     ros2 run crom_examples usage_watch 3
//!
//! Rates need two looks: the first says `null` for them, never zero.

use std::time::Duration;

fn main() {
    crom::init();
    let looks: u32 = match std::env::args().nth(1).map(|n| n.parse()) {
        None => 3,
        Some(Ok(n)) if n > 0 => n,
        _ => {
            eprintln!("usage: usage_watch [looks]");
            std::process::exit(2);
        }
    };
    if let Err(why) = run(looks) {
        eprintln!("usage_watch: {why}");
        std::process::exit(1);
    }
}

fn run(looks: u32) -> Result<(), String> {
    let domain = crom::Domain::from_env().map_err(|e| e.to_string())?;
    // A watch of the domain of the environment: no component of its own.
    let mut watch = crom::system::Watch::new(&domain)?;
    for look in 0..looks {
        if look > 0 {
            std::thread::sleep(Duration::from_secs(1));
        }
        // Each answer of the core ends its line.
        print!("{}", watch.usage()?);
    }
    Ok(())
}
