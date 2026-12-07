// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::nurbs::{
    b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic::Curve as NurbCurve,
    math::{CPoint, NOW, NOZ}, srf_basic::Surface as NurbSurface,
};
use std::error::Error;

include!(concat!(env!("OUT_DIR"), "/singular_surface_split.rs"));

// Mirror the library's error filter at the fixture boundary where it is private.
fn ignored<T>(value: Result<T>) -> Result<Option<T>> {
    match value {
        Ok(value) => Ok(Some(value)),
        Err(error) if matches!(error, SolidError::Unported { .. } | SolidError::Cancelled { .. }
            | SolidError::FaceTrimsUnavailable { .. } | SolidError::PreparationRequired { .. })
            || error.is_not_certified() => Err(error),
        Err(_) => Ok(None),
    }
}

fn patch(heights: &[f64], reversed: bool) -> Surface {
    let degree = heights.len() - 1;
    let control = heights.iter().enumerate().map(|(i, &h)| {
        let x = i as f64 / degree as f64;
        let (low, high) = if reversed { (1., -1.) } else { (0., 1.) };
        vec![CPoint::new(x, low, -h / 2., NOW), CPoint::new(x, high, h / 2., NOW)]
    }).collect();
    let u = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
    let spline = NurbSurface::new(control, degree, 1, u, vec![0., 0., 1., 1.]).unwrap();
    Surface::from(BSplineSurface::from_gw_nurb(&spline))
}

fn trace(y: f64, uv: bool, rational: bool) -> Curve {
    let points = [0., 1.].into_iter().map(|x| {
        let w = if rational { 1. + x } else { 1. };
        CPoint::new(w * x, w * y, if uv { NOZ } else { 0. }, if rational { w } else { NOW })
    }).collect();
    let spline = NurbCurve::new(points, 1, vec![0., 0., 2.5, 2.5]).unwrap();
    Curve::from(BSplineCurve::from_gw_nurb(if uv { 2 } else { 3 }, &spline))
}

fn main() -> std::result::Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let first = patch(&[0., 0.], true);
    let crossing = TsectCurveType::Crossing;
    for (key, heights, kind, tolerance, rational) in [
        ("single-crossing", &[-0.4, 0.6][..], crossing, 1e-6, false),
        ("two-crossings", &[0.1875, -0.3125, 0.1875], crossing, 1e-6, false),
        ("near-tangent", &[-0.4, 0.6], TsectCurveType::NearTangent, 1e-6, false),
        ("rational", &[-0.4, 0.6], crossing, 1e-6, true),
        ("parallel-throughout", &[0., 0.], crossing, 1e-6, false),
        ("no-rise", &[-0.0002, 0.0003], crossing, 1e-6, false),
        ("near-end-tolerance", &[-0.05, 0.95], crossing, 0.01, false),
        ("tangent-ignored", &[-0.4, 0.6], TsectCurveType::Tangent, 1e-6, false),
    ] {
        let second = patch(heights, false);
        let mut xyz = vec![trace(0.5, false, rational)];
        let mut uv1 = vec![trace(0.25, true, rational)];
        let mut uv2 = vec![trace(0.5, true, rational)];
        let mut kinds = vec![kind];
        let mut deviations = vec![2e-8];
        split_curves_at_singular_points(&k, &first, &second, tolerance, &mut xyz, &mut uv1, &mut uv2,
            &mut kinds, &mut deviations)?;
        let mut pieces = Vec::new();
        for (((space, a), b), (kind, deviation)) in xyz.iter().zip(&uv1).zip(&uv2).zip(kinds.into_iter().zip(deviations)) {
            let mut row = Vec::new();
            for curve in [space, a, b] {
                let (knots, _) = curve.knots(&k, None)?;
                let (lo, hi) = (*knots.first().unwrap(), *knots.last().unwrap());
                let p = curve.evaluate_point(&k, lo)?;
                let q = curve.evaluate_point(&k, hi)?;
                row.extend([lo, hi, p.x, p.y, q.x, q.y]);
            }
            row.extend([if kind == crossing { 0. } else if kind == TsectCurveType::Tangent { 1. } else { 3. }, deviation]);
            pieces.push(row);
        }
        pieces.sort_by(|a, b| a[0].total_cmp(&b[0]));
        print!("{key}\t{}", pieces.len());
        for value in pieces.iter().flatten() {
            print!("\t{value:.17e}");
        }
        println!();
    }
    Ok(())
}
