// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use serde_json::{Value, json};
use solidcore::{SolidError, error::surface::SurfaceFailure};
use std::error::Error;

#[path = "../../SolidCore/src/revolution_inversion_fixture.rs"]
mod fixture;
use fixture::{Domain, Inversion, print_solution};

fn main() -> Result<(), Box<dyn Error>> {
    fixture::run(observe)
}

fn observe(_: Domain, key: &str, result: Inversion) -> Result<(), Box<dyn Error>> {
    let expected = match key {
        "outside-sweep" => Some(SurfaceFailure::PointOutsideSweep),
        "off-profile" | "unbounded-above" | "unbounded-below" | "unbounded-off-spline" => {
            Some(SurfaceFailure::PointOffSurface)
        }
        _ => None,
    };
    match result {
        Ok((uv, location)) if expected.is_none() => print_solution(key, uv, location),
        Err(error) if expected.as_ref().is_some_and(|reason| error.surface_failure() == Some(reason)) => {
            println!("{key}\t0");
            println!("record\t{key}-refusal\t{}", detail(&error));
        }
        actual => return Err(format!("{key}: expected refusal {expected:?}, got {actual:?}").into()),
    }
    Ok(())
}

fn detail(error: &SolidError) -> Value {
    json!({
        "kind": format!("{:?}", error.kind()),
        "operation": error.operation(),
        "surface_reason": error.surface_failure().map(|reason| format!("{reason:?}")),
        "status": error.sm_status(),
        "cause": error.cause().map(detail),
    })
}
