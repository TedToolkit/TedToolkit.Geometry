// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::error::surface::SurfaceFailure;
use std::error::Error;

mod revolution_inversion_fixture;
use revolution_inversion_fixture::{Domain, Inversion, print_solution};

fn main() -> Result<(), Box<dyn Error>> {
    revolution_inversion_fixture::run(observe)
}

fn observe(domain: Domain, key: &str, result: Inversion) -> Result<(), Box<dyn Error>> {
    match domain {
        Domain::Bounded => match result {
            Ok((uv, location)) => print_solution(key, uv, location),
            Err(error) if key == "outside-sweep" && matches!(error.surface_failure(), Some(SurfaceFailure::OutsideDomain(_))) => println!("{key}\t0"),
            Err(error) if key == "off-profile" && matches!(error.surface_failure(), Some(SurfaceFailure::OffSurface(_))) => println!("{key}\t0"),
            Err(error) => return Err(error.into()),
        },
        Domain::Unbounded => match result {
            Ok((uv, location)) if !matches!(key, "unbounded-above" | "unbounded-below" | "unbounded-off-spline") => print_solution(key, uv, location),
            Err(error) if matches!(key, "unbounded-above" | "unbounded-below" | "unbounded-off-spline")
                && matches!(error.surface_failure(), Some(SurfaceFailure::OffSurface(_))) => println!("{key}\t0"),
            other => return Err(format!("{key}: {other:?}").into()),
        },
    }
    Ok(())
}
