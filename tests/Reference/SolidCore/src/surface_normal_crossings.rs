// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises SurfaceProjectedIntersect from curve/curve/p9.rs and geom/global_solver.rs.

use std::error::Error;

use solidcore::{
    Kernel, Vec3,
    curve::{curve::{Curve, CurveEvaluate, p9::CurveSolveOptions}, crv_on_surf::CrvOnSurf},
    error::Result,
    geom::{extent1d::Extent1d, extent2d::Extent2d, global_solver::{SolutionRequested, SolverOperation}},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::surface::{Surface, p4::NoObject},
};

use super::conical_apex_and_torus_offset::emit;

pub fn run() -> std::result::Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    for name in ["plane-above", "plane-below", "plane-two", "trace-window", "plane-miss",
        "both-endpoints", "saddle-above", "saddle-below", "projected-overlap"]
    {
        let saddle = name.starts_with("saddle");
        let uv = Extent2d::from_bounds(0., 0., 1., 1.);
        let domain = Extent1d::from_min_max(0., 1.);
        let trace_domain = if name == "trace-window" { Extent1d::from_min_max(0.5, 1.) } else { domain };
        let v = if saddle { 0.25 } else { 0.4 };
        let control_net = vec![
            vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0., 1., 0., 1.)],
            vec![CPoint::new(1., 0., 0., 1.), CPoint::new(1., 1., if saddle { 1. } else { 0. }, 1.)],
        ];
        let k2 = vec![0., 0., 1., 1.];
        let basis = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(control_net, 1, 1, k2.clone(), k2)?, false));
        let trim = spline(2, &[[0., v, 0.], [1., v, 0.]])?;
        let trace = Curve::from(CrvOnSurf::new(&k, trim, basis, Some(uv), 0)?);
        let controls: Vec<[f64; 3]> = match name {
            "plane-above" => vec![[0.3, 0., 2.], [0.3, 1., 2.]],
            "plane-below" => vec![[0.72, 0., -3.], [0.72, 1., -3.]],
            "plane-two" | "trace-window" => vec![[0., 0.55, 1.], [0.5, 0.15, 1.], [1., 0.55, 1.]],
            "both-endpoints" => vec![[1., 0., 1.], [1., 0.4, 1.]],
            "plane-miss" => vec![[0.3, 0.7, 1.], [0.6, 0.8, 1.]],
            "projected-overlap" => vec![[0., 0.4, 2.], [1., 0.4, 2.]],
            _ => {
                let s = 0.65;
                let lift = if name == "saddle-above" { 0.5 } else { -0.5 };
                let p = Vec3::new(s, v, s * v) + lift * Vec3::new(-v, -s, 1.);
                vec![(p - 0.4 * Vec3::Y).to_array(), (p + 0.6 * Vec3::Y).to_array()]
            }
        };
        emit_crossings(&k, name, &spline(3, &controls)?, &trace, trace_domain)?;
    }
    ruling_crossings(&k)?;
    Ok(())
}

fn ruling_crossings(k: &Kernel) -> Result<()> {
    let uv = Extent2d::from_bounds(0., 0., 1., 1.);
    let domain = Extent1d::from_min_max(0., 1.);
    for (name, top_radius, swapped, depth) in [
        ("cylinder-ruling-overlap", 3., false, 0.75),
        ("cone-ruling-overlap", 4., false, -0.5),
        ("cone-ruling-swapped", 4., true, -0.5),
        ("ruling-transverse", 4., false, 1.),
        ("ruling-miss", 3., false, 0.5),
    ] {
        let q = std::f64::consts::FRAC_1_SQRT_2;
        let mut controls: Vec<Vec<CPoint>> = [(1., 0., 1.), (1., 1., q), (0., 1., 1.)].into_iter()
            .map(|(x, y, w)| vec![CPoint::new(3. * x * w, 3. * y * w, 0., w),
                CPoint::new(top_radius * x * w, top_radius * y * w, 6. * w, w)]).collect();
        let (mut pu, mut pv) = (2, 1);
        let (mut ku, mut kv) = (vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]);
        if swapped {
            controls = (0..2).map(|j| controls.iter().map(|row| row[j]).collect()).collect();
            std::mem::swap(&mut pu, &mut pv);
            std::mem::swap(&mut ku, &mut kv);
        }
        let basis = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(controls, pu, pv, ku, kv)?, false));
        let trim = if swapped { [[0., 0.5, 0.], [1., 0.5, 0.]] } else { [[0.5, 0., 0.], [0.5, 1., 0.]] };
        let trace = Curve::from(CrvOnSurf::new(k, spline(2, &trim)?, basis, Some(uv), 0)?);
        let slope = (top_radius - 3.) / 6.;
        let normal = Vec3::new(q, q, -slope).unitize()?;
        let point = |t: f64| Vec3::new(q * (3. + 6. * slope * t), q * (3. + 6. * slope * t), 6. * t) + depth * normal;
        let tangent = Vec3::new(-q, q, 0.);
        let points = match name {
            "ruling-transverse" => [point(0.65) - 0.35 * tangent, point(0.65) + 0.65 * tangent],
            "ruling-miss" => [point(0.) + 2. * tangent, point(1.) + 2. * tangent],
            _ => [point(0.), point(1.)],
        };
        emit_crossings(k, name, &spline(3, &points.map(Vec3::to_array))?, &trace, domain)?;
    }
    Ok(())
}

fn emit_crossings(k: &Kernel, name: &str, spatial: &Curve, trace: &Curve, trace_domain: Extent1d) -> Result<()> {
    let results = spatial.global_curve_solve::<NoObject>(k, &spatial.natural_interval(), trace, &trace_domain,
        SolverOperation::SurfaceProjectedIntersect, 1e-8, &CurveSolveOptions::default(), SolutionRequested::All)?;
    let mut sorted: Vec<_> = results.as_slice().iter().collect();
    sorted.sort_by(|a, b| a.start.parameters[0].total_cmp(&b.start.parameters[0]));
    let mut row = vec![sorted.len() as f64];
    for result in sorted {
        let t = result.start.param(0)?;
        let s = result.start.param(1)?;
        let a = spatial.evaluate_point(k, t)?;
        let b = trace.evaluate_point(k, s)?;
        let normal = trace.as_crv_on_surf().unwrap().evaluate_surface_normal(k, s, false)?.normal;
        row.extend([f64::from(result.solution_type.code()), t, s]);
        row.extend(a.to_array());
        row.extend(b.to_array());
        row.extend([(a - b).dot(normal), (a - b).cross(normal).length()]);
        row.extend([result.end.param(0)?, result.end.param(1)?]);
    }
    emit(name, row);
    Ok(())
}

fn spline(dimension: u64, controls: &[[f64; 3]]) -> Result<Curve> {
    let knots = vec![vec![0.; controls.len()], vec![1.; controls.len()]].concat();
    let points: Vec<_> = controls.iter().map(|&[x, y, z]| CPoint::new(x, y, z, 1.)).collect();
    let degree = controls.len() - 1;
    Ok(Curve::from(BSplineCurve::from_data(dimension, degree, knots.len() - 1, degree, &points, &knots)?))
}
