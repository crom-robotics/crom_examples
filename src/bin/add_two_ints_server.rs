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

//! The ROS 2 demo service server, in CROM: `ros2 run crom_examples add_two_ints_server`.
//!
//! Answers `/add_two_ints` (example_interfaces/srv/AddTwoInts). Its activity has no clock:
//! it runs as soon as it is asked (D-161), and its thread sleeps in between.

use crom::{Component, Schedule};
use example_interfaces::srv::{AddTwoInts, AddTwoInts_Response};

fn main() -> Result<(), crom::Error> {
    crom::init();
    let mut adder = Component::new("add_two_ints_server")?;
    let service = adder.serve::<AddTwoInts>("/add_two_ints")?;
    let mut log = adder.logger();
    let mut answer = adder.activity("answer", Schedule::on_requests())?;
    answer.step(service, move |_, service| {
        service
            .serve(|request| {
                log.info(&format!("Incoming request a: {} b: {}", request.a, request.b));
                AddTwoInts_Response { sum: request.a.wrapping_add(request.b) }
            })
            .map(|_| ())
    })?;
    adder.info("Ready to add two ints");
    crom::run(&[&adder], vec![answer], vec![])?;
    Ok(())
}
