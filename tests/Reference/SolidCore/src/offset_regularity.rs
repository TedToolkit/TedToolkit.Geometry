// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays certify_regular in offset/construction/sheets.rs.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};
use solidcore::{
    Kernel,
    nurbs::{math::CPoint, srf_basic::Surface},
    offset::construction::sheets::{Regularity, certify_regular},
};
use super::{conical_apex_and_torus_offset::emit, offset_singularity::net};

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let cylinder = net(&[(10., 0., 1.), (10., 10., FRAC_1_SQRT_2), (0., 10., 1.)],
        vec![0., 0., 0., 1., 1., 1.])?;
    let parabola = net(&[(-10., 0., 1.), (0., 10., 1.), (10., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?;
    let two = net(&[(-10., 0., 1.), (-5., 5., 1.), (5., 5., 1.), (10., 0., 1.)],
        vec![0., 0., 0., 0.5, 1., 1., 1.])?;
    let flat = Surface::new(
        [[(0., 0.), (0., 10.)], [(5., 0.), (0., 15.)], [(10., 0.), (5., 15.)]]
            .map(|row| row.map(|(x, y)| CPoint::new(x, y, 0., 1.)).to_vec()).to_vec(),
        2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?;
    let elevated = elevate_cylinder(&cylinder, 7, 3)?;
    let record = |name, surface, distances: &[f64], domain| -> Result<(), Box<dyn Error>> {
        let mut row = vec![];
        for &d in distances {
            row.extend(match certify_regular(&k, surface, d, domain)? {
                Regularity::NotCertified => [0., 0.],
                Regularity::Regular => [1., 0.],
                Regularity::Folds { largest } => [2., largest],
            });
        }
        emit(name, row);
        Ok(())
    };
    record("cylinder", &cylinder, &[-9., -10., -10.5, 2.], None)?;
    record("parabola", &parabola, &[2., 5., 9.5, -11., 11.], None)?;
    record("two-spline-spans", &two, &[9.5, 11.], None)?;
    record("clipped-parabola", &parabola, &[11., 15.], Some([0., 0.3, 0.1, 0.9]))?;
    record("flat-pole", &flat, &[1., -1.], None)?;
    record("septic-cylinder", &elevated, &[2., -9., -10.5], None)?;
    Ok(())
}

fn elevate_cylinder(source: &Surface, p: usize, q: usize) -> solidcore::Result<Surface> {
    fn elevate(row: &[CPoint]) -> Vec<CPoint> {
        let mut result = vec![row[0]];
        for i in 1..row.len() {
            let a = row[i - 1];
            let b = row[i];
            let t = i as f64 / row.len() as f64;
            result.push(CPoint::new(a.x * t + b.x * (1. - t), a.y * t + b.y * (1. - t),
                a.z * t + b.z * (1. - t), a.w * t + b.w * (1. - t)));
        }
        result.push(row[row.len() - 1]);
        result
    }
    let mut net = source.cpts();
    while net.len() < p + 1 {
        let columns = (0..net[0].len())
            .map(|j| elevate(&net.iter().map(|row| row[j]).collect::<Vec<_>>())).collect::<Vec<_>>();
        net = (0..columns[0].len()).map(|i| columns.iter().map(|c| c[i]).collect()).collect();
    }
    while net[0].len() < q + 1 {
        net = net.iter().map(|row| elevate(row)).collect();
    }
    let knots = |d| [vec![0.; d + 1], vec![1.; d + 1]].concat();
    Surface::new(net, p, q, knots(p), knots(q))
}
