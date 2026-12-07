// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays proved_singular in offset/construction/sheets.rs.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};
use solidcore::{
    nurbs::{math::CPoint, srf_basic::Surface},
    offset::construction::sheets::proved_singular,
};
use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    let cylinder = net(&[(10., 0., 1.), (10., 10., FRAC_1_SQRT_2), (0., 10., 1.)],
        vec![0., 0., 0., 1., 1., 1.])?;
    let parabola = net(&[(-10., 0., 1.), (0., 10., 1.), (10., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?;
    let two = net(&[(-10., 0., 1.), (-5., 5., 1.), (5., 5., 1.), (10., 0., 1.)],
        vec![0., 0., 0., 0.5, 1., 1., 1.])?;
    let record = |name, surface, distances: &[f64], domain| -> Result<(), Box<dyn Error>> {
        let mut row = vec![];
        for &d in distances {
            if let Some(site) = proved_singular(surface, d, domain, 1e-6)? {
                row.extend([if site.collapses { 1. } else { 2. }, site.radius]);
            } else {
                row.extend([0., 0.]);
            }
        }
        emit(name, row);
        Ok(())
    };
    record("cylinder", &cylinder, &[-9.99, -10., -10. + 5e-7, -10. - 5e-7, -10.5, 10., 25., 0.], None)?;
    record("parabola", &parabola, &[-11., 9.5, 10., 11.], None)?;
    record("two-spline-spans", &two, &[9.5, 10., 11.], None)?;
    record("clipped-parabola", &parabola, &[11., 12., 15.], Some([0., 0.3, 0.1, 0.9]))?;
    Ok(())
}

pub(super) fn net(controls: &[(f64, f64, f64)], knots_u: Vec<f64>) -> solidcore::Result<Surface> {
    let rows = controls.iter().map(|&(x, y, w)| vec![
        CPoint::new(x * w, y * w, 0., w), CPoint::new(x * w, y * w, 20. * w, w),
    ]).collect();
    Surface::new(rows, 2, 1, knots_u, vec![0., 0., 1., 1.])
}
