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

//! How much memory a topic takes, and how it grows (see `docs/memory.md` of CROM).
//!
//! Once per second publishes a longer note on two topics. `/notes` is elastic, the
//! default: it starts small and its memory grows when a note does not fit, with nothing
//! lost. `/notes_fixed` is declared fixed with 2 KiB, as real time needs: its memory
//! never grows, and a note that does not fit is refused. `crom topic info /notes` says how
//! often it grew.

use crom::msg::ExampleString;
use crom::{Component, Error, Options, Rate};

fn main() -> Result<(), Error> {
    crom::init();
    let mut component = Component::new("memory")?;
    let mut notes = component.connect_out::<ExampleString>("/notes")?;
    let mut fixed =
        component.connect_out_with::<ExampleString>("/notes_fixed", Options::with_capacity(2048).fixed())?;
    let mut rate = Rate::new(1.0);
    let mut count = 0usize;
    while crom::ok() {
        count += 1;
        let note = ExampleString::new(format!("note {count}: {}", "x".repeat(1500 * count)));
        notes.set(&note)?;
        println!("A note of {} characters: /notes has room for {} bytes", note.data.len(), notes.capacity());
        match fixed.set(&note) {
            Ok(_) => println!("  /notes_fixed took it too"),
            Err(Error::TooLarge { .. }) => {
                println!("  /notes_fixed refused it: it never grows past {} bytes", fixed.capacity())
            }
            Err(e) => return Err(e),
        }
        rate.sleep();
    }
    Ok(())
}
