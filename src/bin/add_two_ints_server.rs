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

//! The ROS 2 demo service, served by a CROM component: `ros2 run crom_examples add_two_ints_server`.
//!
//! Serves `example_interfaces/srv/AddTwoInts` on `/add_two_ints`. There is no callback:
//! a hundred times per second the step looks at the requests that arrived and answers them.

use crom::Component;
use crom_example_interfaces::srv::{AddTwoInts, AddTwoInts_Response};
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut component = Component::new("add_two_ints_server")?;
    let mut service = component.serve::<AddTwoInts>("/add_two_ints")?;
    component.info("Ready to add two ints");
    while crom::ok() {
        // Sleeps until it is asked: no rate to choose.
        if service.wait(Duration::from_secs(1))? {
            service.serve(|request| {
                component.info(&format!("Incoming request a: {} b: {}", request.a, request.b));
                AddTwoInts_Response { sum: request.a.wrapping_add(request.b) }
            })?;
        }
    }
    Ok(())
}
