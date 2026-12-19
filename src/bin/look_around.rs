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

//! What a tool outside CROM sees of a domain: `ros2 run crom_examples look_around`.
//!
//! It asks the core what `crom topic list` and `crom ps` say (D-125), as their `--json`
//! says it, and tells the topics with their types and the components with their place: any
//! tool, in any language, sees the system as `crom` does. Start `talker` first.

use crom::system::json::{parse, Value};
use crom::Component;

fn main() {
    crom::init();
    if let Err(e) = look() {
        eprintln!("look_around: {e}");
        std::process::exit(1);
    }
}

fn look() -> Result<(), String> {
    let me = Component::new("look_around").map_err(|e| e.to_string())?;
    let topics = parse(&crom::system::answer(me.domain(), "topic list", None)?)?;
    for topic in topics.get("topics").and_then(Value::as_list).unwrap_or_default() {
        let name = topic.get("name").and_then(Value::as_str).unwrap_or("?");
        let types: Vec<&str> =
            topic.get("types").and_then(Value::as_list).unwrap_or_default().iter().filter_map(Value::as_str).collect();
        println!("topic {name} [{}]", types.join(", "));
    }
    let ps = parse(&crom::system::answer(me.domain(), "ps", None)?)?;
    for node in ps.get("nodes").and_then(Value::as_list).unwrap_or_default() {
        let name = node.get("node").and_then(Value::as_str).unwrap_or("?");
        let place = node.get("where").and_then(Value::as_str).unwrap_or("?");
        println!("component {name} ({place})");
    }
    Ok(())
}
