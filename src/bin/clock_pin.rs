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

//! The clock of the domain from a program: `ros2 run crom_examples clock_pin [PIN]`.
//!
//! It pins the clock as `crom clock pin` does (`system` by default; `sim`, `gazebo
//! [<world>]`), says what it is pinned to, and takes the pin away (D-125). A pin lasts while
//! the daemon of the domain lives: start `talker` first.

use crom::clock::{pin, pinned, Pin};
use crom::Domain;

fn main() {
    crom::init();
    if let Err(e) = run() {
        eprintln!("clock_pin: {e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), crom::Error> {
    let which = Pin::parse(&std::env::args().nth(1).unwrap_or_else(|| "system".into()))?;
    let domain = Domain::from_env()?;
    let shown = |p: Option<Pin>| p.map_or("None".to_string(), |p| p.to_string());
    pin(&domain, Some(&which))?;
    println!("pinned to {}", shown(pinned(&domain)));
    pin(&domain, None)?;
    println!("unpinned: {}", shown(pinned(&domain)));
    Ok(())
}
