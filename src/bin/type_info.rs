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

//! The message types installed, and the text of one: `ros2 run crom_examples type_info [TYPE]`.
//!
//! It asks the core what is installed and the definition of a type as ROS 2 bags keep it
//! (D-125), with no package generated for it: what a recorder or a bridge needs.

use crom::types::{installed_definition, installed_interfaces, installed_types, ShareDirs};

fn main() {
    crom::init();
    let ros_type = std::env::args().nth(1).unwrap_or_else(|| "std_msgs/msg/Header".to_string());
    let dirs = ShareDirs::from_env();
    println!("{} interfaces, {} types installed", installed_interfaces(&dirs).len(), installed_types(&dirs).len());
    match installed_definition(&ros_type) {
        Ok(text) => print!("{text}"),
        Err(e) => {
            eprintln!("type_info: {e}");
            std::process::exit(1);
        }
    }
}
