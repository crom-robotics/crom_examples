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

//! A dead man's handle (Aud-8): `deadman teleop [orders]` or `deadman driver`.
//!
//! The teleop publishes an order on `/cmd` ten times per second, each good for 300 ms after
//! it is published (`Options::valid_for`); after `orders` of them (default 30) it goes
//! silent, as a teleop whose operator let go, but it does not leave. The driver reads
//! `/cmd` ten times per second and declares nothing: past its 300 ms the last order is as
//! none, and the driver stops.

use crom::{Component, Options, Rate};
use crom_example_interfaces::msg;
use std::time::Duration;

fn main() -> Result<(), crom::Error> {
    crom::init();
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let mut rate = Rate::new(10.0);
    match arguments.first().map(String::as_str) {
        Some("teleop") => {
            let orders: u64 = arguments.get(1).and_then(|a| a.parse().ok()).unwrap_or(30);
            let mut component = Component::new("teleop")?;
            let good_for = Options::default().valid_for(Duration::from_millis(300));
            let mut cmd = component.connect_out_with::<msg::String>("/cmd", good_for)?;
            let mut sent = 0;
            while crom::ok() {
                if sent < orders {
                    sent += 1;
                    cmd.set(&msg::String { data: "forward 0.5".into() })?;
                    if sent == orders {
                        println!("Teleop: the operator let go after {sent} orders");
                    }
                }
                rate.sleep();
            }
        }
        Some("driver") => {
            let mut component = Component::new("driver")?;
            let mut cmd = component.connect_in::<msg::String>("/cmd")?;
            while crom::ok() {
                match cmd.get()? {
                    Some(order) => println!("Driver: {}", order.data),
                    None => println!("Driver: no valid order, stopped"),
                }
                rate.sleep();
            }
        }
        _ => {
            eprintln!("usage: deadman teleop [orders] | deadman driver");
            std::process::exit(2);
        }
    }
    Ok(())
}
