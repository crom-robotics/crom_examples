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

//! A component that keeps an eye on the domain from its step: `ros2 run crom_examples lookout`.
//!
//! Looking at a domain may take a while (the other machines are asked too), and a step never
//! waits. So a step asks for the view once a second, and a later one takes it when it came:
//!
//!     50 Hz:   ask what `crom topic list` says, or take the answer; say what changed
//!
//!     lookout          until Ctrl-C
//!     lookout 200      stop after 200 cycles
//!
//! Start and stop `talker` meanwhile.

use crom::manage::{Asked, AskedOutcome};
use crom::system::json::{parse, Value};
use crom::{Component, Schedule};
use std::collections::BTreeSet;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let cycles: Option<u64> = std::env::args().skip(1).find_map(|a| a.parse().ok()).filter(|n| *n > 0);
    let mut me = Component::new("lookout")?;
    let manager = me.manager()?;
    let mut asked: Option<Asked> = None;
    let mut seen = BTreeSet::new();

    let mut schedule = Schedule::hz(50.0);
    if let Some(cycles) = cycles {
        schedule = schedule.max_cycles(cycles);
    }
    me.run(schedule, (), |ctx, ()| {
        if asked.is_none() && ctx.number() % 50 == 1 {
            asked = Some(manager.system_view("topic list", None)?);
        }
        // Nothing yet: a later step looks again.
        let Some(outcome) = asked.as_ref().and_then(Asked::outcome) else { return Ok(()) };
        asked = None;
        match outcome {
            AskedOutcome::Told(text) => {
                let topics = names(&text);
                topics.difference(&seen).for_each(|topic| println!("new topic {topic}"));
                seen.difference(&topics).for_each(|topic| println!("no more {topic}"));
                seen = topics;
            }
            AskedOutcome::NotDone { why, .. } => println!("not seen: {why}"),
            AskedOutcome::Done => {}
        }
        Ok(())
    })?;
    Ok(())
}

// The names of the topics in what `crom topic list --json` says.
fn names(text: &str) -> BTreeSet<String> {
    let Ok(said) = parse(text) else { return BTreeSet::new() };
    let topics = said.get("topics").and_then(Value::as_list).unwrap_or_default();
    topics.iter().filter_map(|t| t.get("name").and_then(Value::as_str)).map(String::from).collect()
}
