// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays certified_offset in offset/construction/sheets.rs.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};
use solidcore::{Kernel, nurbs::{knots::Side, srf_basic::Surface},
    offset::construction::sheets::certified_offset};
use super::{conical_apex_and_torus_offset::emit, offset_singularity::net};

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let tol = 1e-7;
    let parabola = net(&[(-10., 0., 1.), (0., 10., 1.), (10., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?;
    let two = net(&[(-10., 0., 1.), (-5., 5., 1.), (5., 5., 1.), (10., 0., 1.)],
        vec![0., 0., 0., 0.5, 1., 1., 1.])?;
    let smooth = net(&[(-10., 0., 1.), (-5., 5., 1.), (0., 5., 1.), (5., 5., 1.), (10., 0., 1.)],
        vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.])?;
    let kink = net(&[(-10., 0., 1.), (-5., 5., 1.), (0., 5., 1.), (5., 0., 1.), (10., 0., 1.)],
        vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.])?;
    let cylinder = net(&[(10., 0., 1.), (10., 10., FRAC_1_SQRT_2), (0., 10., 1.)],
        vec![0., 0., 0., 1., 1., 1.])?;
    let record = |name, source: &Surface, distance| -> Result<(), Box<dyn Error>> {
        let fit = certified_offset(&k, source, distance, tol)?;
        let (p, q) = fit.surface.degrees();
        let mut row = vec![fit.bound, p as f64, q as f64];
        for (u, v) in [(0., 0.), (0.17, 0.31), (0.5, 0.5), (0.83, 0.73), (1., 1.)] {
            let x = fit.surface.eval(u, v, Side::Left, Side::Left)?;
            row.extend([x.x, x.y, x.z]);
        }
        emit(name, row);
        Ok(())
    };
    record("parabola-out", &parabola, 2.)?;
    record("parabola-in", &parabola, -11.)?;
    record("two-spans", &two, 5.)?;
    record("smooth-c0-join", &smooth, 2.)?;
    record("cylinder-out", &cylinder, 1.)?;
    record("cylinder-in", &cylinder, -3.)?;
    emit("kink-refusal", [f64::from(certified_offset(&k, &kink, 2., tol).is_err())]);
    Ok(())
}
