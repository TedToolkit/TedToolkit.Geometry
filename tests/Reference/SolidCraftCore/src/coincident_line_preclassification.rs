// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use serde_json::json;
use solidcore::{Kernel, kernel::UpstreamFixes};
use std::{env, error::Error};

#[allow(dead_code)]
#[path = "../../SolidCore/src/coincident_line_preclassification.rs"]
mod fixture;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args().skip(1);
    let profile = args.next().unwrap_or_else(|| "default".to_owned());
    let make_kernel: fn() -> Kernel = match (profile.as_str(), args.next()) {
        ("default", None) => Kernel::default,
        ("all", None) => || Kernel {
            fixes: UpstreamFixes::all(),
            ..Kernel::default()
        },
        _ => return Err("usage: coincident-line-preclassification [default|all]".into()),
    };
    println!("record\tkernel-profile\t{}", json!({ "profile": profile }));
    fixture::run(make_kernel, true)?;
    Ok(())
}
