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

//! A console: what a tool that manages a system does (Crom Manager does it in a browser),
//! without being a component itself. It says every parameter of a component with its value,
//! takes it through a transition if asked, and says what the audit trail wrote: the change,
//! in the name of whoever the console acts for (`CROM_ACTOR`).
//!
//!     ros2 run crom_examples run_reconfigure &
//!     CROM_ACTOR=console:alice ros2 run crom_examples console /robot deactivate
//!
//! Each answer is the JSON text the core gives, as a console passes it to its page.

use crom::manage::{AskedOutcome, Manager};
use crom::Transition;
use std::time::Duration;

fn main() {
    crom::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (node, transition) = match args.as_slice() {
        [node] => (node, None),
        [node, t] => (node, Some(t)),
        _ => {
            eprintln!("usage: console <component> [configure|activate|deactivate|cleanup|shutdown]");
            std::process::exit(2);
        }
    };
    if let Err(why) = run(node, transition.map(String::as_str)) {
        eprintln!("console: {why}");
        std::process::exit(1);
    }
}

fn run(node: &str, transition: Option<&str>) -> Result<(), String> {
    let domain = crom::Domain::from_env().map_err(|e| e.to_string())?;
    // The domain of the environment, asked as this program: no component of its own.
    let manager = Manager::new(&domain, Duration::from_secs(5)).map_err(|e| e.to_string())?;
    let asked = manager.system_view("param describe", Some(node)).map_err(|e| e.to_string())?;
    match asked.wait(Duration::from_secs(10)).map_err(|e| e.to_string())? {
        // Each answer of the core ends its line.
        AskedOutcome::Told(json) => print!("{json}"),
        other => return Err(format!("{other:?}")),
    }
    if let Some(name) = transition {
        let t = Transition::from_name(name).ok_or(format!("'{name}' is not a transition"))?;
        match manager.transition(node, t).wait(Duration::from_secs(10)).map_err(|e| e.to_string())? {
            AskedOutcome::Done => println!("{node} {name}: done"),
            AskedOutcome::NotDone { why, .. } => println!("{node} {name}: not done ({why})"),
            AskedOutcome::Told(_) => {}
        }
    }
    // Who changed what in the last minute, this console among them.
    print!("{}", crom::system::answer(&domain, "audit", Some("1min"))?);
    Ok(())
}
