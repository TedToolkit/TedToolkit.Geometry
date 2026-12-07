// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

pub use solidcore::{error, eval, geom, nurbs, surface};
use solidcore::{Result, SolidError, Vec3};
use geom::vector2d::Point2;
use nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic};

// The production routines are private. Compile the pinned source without modifying its checkout.
#[allow(dead_code)]
#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/surface/extend/measure.rs"]
mod measure;

fn not_exact(_: Option<f64>) -> SolidError {
    SolidError::invalid_input("continuation_reference", "length cannot be certified")
}

fn op_err() -> SolidError {
    SolidError::invalid_input("continuation_reference", "missing spline form")
}

fn main() -> Result<()> {
    let step = 2_f64.powi(-41);
    for (key, upper_weight, final_weight, start, end) in [
        ("short-u", 1., 1., Point2::new(1. - step, 0.5), Point2::new(1., 0.5)),
        ("short-v", 1., 1., Point2::new(0.5, step), Point2::new(0.5, 0.)),
        ("rational-u", 2., 1., Point2::new(1. - step, 0.5), Point2::new(1., 0.5)),
        ("nonlinear-u", 1., 9., Point2::new(0.5, 0.5), Point2::new(1., 0.5)),
    ] {
        let base = 1e9;
        let make = |dx, dy, w| CPoint::new((base + dx) * w, (-base + dy) * w, base * w, w);
        let rows = vec![vec![make(0., 0., 1.), make(0., 4., upper_weight)],
            vec![make(8., 0., final_weight), make(12., 4., upper_weight * final_weight)]];
        let net = srf_basic::Surface::new(rows, 1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.])?;
        let surface = BSplineSurface::from_nurb(net, upper_weight != 1. || final_weight != 1.);
        report(key, measure::chord(&surface, start, end)?);
    }
    for (key, chord, radius, a, b, error) in [
        ("arc-short", (2., 1e-8), (2., 1e-8), Vec3::X, Vec3::Y, 1e-9),
        ("arc-long", (2., 1e-8), (2., 1e-8), Vec3::X, -Vec3::Y, 1e-9),
        ("arc-diameter", (4., 1e-10), (2., 1e-9), Vec3::X, -Vec3::Y, 1e-9),
        ("arc-ambiguous", (2., 1e-8), (2., 1e-8), Vec3::X, Vec3::X, 1e-9),
        ("arc-radius-unresolved", (2., 1e-8), (2., 2.), Vec3::X, Vec3::Y, 1e-9),
    ] {
        let sense = measure::turn_sign(a, b, Vec3::Z, error, error);
        report(key, measure::oriented_arc(chord, radius, sense)?);
    }
    Ok(())
}

fn report(key: &str, value: (f64, f64)) {
    let across = measure::across(value);
    if across.enclosure.upper.is_finite() {
        println!("{key}\t1\t{:.17e}\t{:.17e}\t{:.17e}",
            value.0, across.enclosure.lower, across.enclosure.upper);
    } else {
        println!("{key}\t0");
    }
}
