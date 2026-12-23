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
//! A supervisor of other components: `ros2 run crom_examples supervisor`.
//!
//! It looks at `relay` without touching it: its life cycle and its cycles (what `crom ps`
//! shows) and the rate of its topic `/relay`, measured without subscribing (what `crom top`
//! shows). Then it takes it out of work and back, asking without waiting and following how
//! it went (what `crom lifecycle set` does). Start `talker` and `relay` first.

use crom::manage::AskedOutcome;
use crom::observe::{component as observe, TopicWatch};
use crom::{Component, State, Transition};
use std::time::{Duration, Instant};

fn main() -> Result<(), crom::Error> {
    crom::init();
    let me = Component::new("supervisor")?;
    let domain = me.domain().clone();
    // Until relay runs.
    let start = Instant::now();
    let seen = loop {
        if let Ok(seen) = observe(&domain, "/relay") {
            if seen.state == Some(State::Active) {
                break seen;
            }
        }
        if start.elapsed() > Duration::from_secs(10) {
            eprintln!("supervisor: /relay is not running (start talker and relay first)");
            std::process::exit(1);
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    let hz = seen.cycles.first().map_or(0.0, |c| 1e9 / c.status.period_ns.max(1) as f64);
    println!("/relay: active, {} cycle(s), the first at {hz:.1} Hz", seen.cycles.len());
    // Its topic, between two looks.
    let mut watch = TopicWatch::new(&domain, "/relay")?;
    watch.look();
    std::thread::sleep(Duration::from_secs(2));
    let topic = watch.look();
    println!("/relay (topic): {} writer(s), {:.1} per second", topic.writers, topic.hz.unwrap_or(0.0));
    // Out of work and back, without waiting; here the program has nothing else to do, so it
    // waits for each answer.
    let manager = me.manager()?;
    let said = |answer: AskedOutcome| match answer {
        AskedOutcome::Done => "done".to_string(),
        AskedOutcome::Told(text) => text,
        AskedOutcome::NotDone { why, .. } => format!("not done ({why})"),
    };
    println!(
        "deactivate: {}",
        said(manager.transition("/relay", Transition::Deactivate).wait(Duration::from_secs(5))?)
    );
    let now = observe(&domain, "/relay").ok().and_then(|v| v.state).map_or("unknown", State::name);
    println!("/relay: {}", now.to_lowercase());
    println!("activate: {}", said(manager.transition("/relay", Transition::Activate).wait(Duration::from_secs(5))?));
    Ok(())
}
