// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Kernel, Result, Vec3};
use solidcore::curve::{curve::Curve, line::Line};
use solidcore::geom::{axis2_placement::Axis2Placement, extent2d::Extent2d};
use solidcore::nurbs::{
    b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::CPoint, srf_basic,
};
use solidcore::surface::{
    cone::Cone, plane::Plane, sphere::{Sphere, SphereOptions}, surf_of_extrusion::p1::SurfOfExtrusion,
    surface::{fold_certificate::{certify_no_fold, FoldCertificate, NotProvedReason}, Surface},
    surf_of_revolution::SurfOfRevolution,
    torus::{Torus, TorusOptions},
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let box_of = Extent2d::from_bounds;
    let unit = box_of(0., 0., 1., 1.);
    let wide = box_of(0., 0., 1.5, 1.);
    let plane = Surface::from(Plane::from_normal(Vec3::ZERO, Vec3::Z));
    emit(&kernel, "plane", &plane, unit, wide)?;
    emit(&kernel, "invalid-domain", &plane, unit, box_of(0., 0., 0., 1.))?;

    let sphere_domain = box_of(0., -45., 90., 90.);
    let sphere = Surface::from(Sphere::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y, sphere_domain, 2.,
        SphereOptions::default())?);
    emit(&kernel, "sphere-rim", &sphere, sphere_domain, box_of(-20., -60., 100., 90.))?;
    emit(&kernel, "sphere-past-pole", &sphere, sphere_domain, box_of(0., -45., 90., 95.))?;

    let radial = box_of(0., 0., 90., 1.);
    let cylinder = Surface::from(Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2.,
        0., 90., 1., false, false, false));
    emit(&kernel, "cylinder-turn", &cylinder, radial, box_of(-45., -1., 420., 2.))?;
    let mut cone = Cone::create_canonical(&kernel, &Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Y),
        1., 2., 1., false, false)?;
    cone.adjust_step_uv_domain(&kernel, &radial)?;
    let cone = Surface::from(cone);
    emit(&kernel, "cone-short", &cone, radial, box_of(0., -0.8, 90., 1.))?;
    emit(&kernel, "cone-apex", &cone, radial, box_of(0., -1., 90., 1.))?;
    emit(&kernel, "cone-past-apex", &cone, radial, box_of(0., -1.25, 90., 1.))?;

    let torus_domain = box_of(0., 0., 90., 60.);
    for (key, major, minor, end) in [("torus-full-tube", 4., 1., 360.), ("spindle-fold", 1., 2., 360.)] {
        let torus = Surface::from(Torus::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y,
            torus_domain, major, minor, TorusOptions::default())?);
        emit(&kernel, key, &torus, torus_domain, box_of(0., 0., 90., end))?;
    }

    let sheet = polynomial(&[&[[0., 0.], [0., 1.]], &[[1., 0.], [1., 0.5]]])?;
    emit(&kernel, "bilinear-short", &sheet, unit, box_of(0., 0., 1.9, 1.))?;
    emit(&kernel, "bilinear-fold", &sheet, unit, box_of(0., 0., 2.5, 1.))?;
    let cubic = polynomial(&[
        &[[0., 0.], [1. / 3., 0.], [2. / 3., 0.], [1., 1.]],
        &[[1., 0.], [4. / 3., 0.], [5. / 3., 0.], [2., 1.]],
    ])?;
    emit(&kernel, "cubic-edge", &cubic, unit, box_of(0., -1., 1., 1.))?;
    let between_samples = polynomial(&[
        &[[0., 0.], [1. / 3., 0.], [2. / 3., 1.], [1., 67.]],
        &[[1., 0.], [4. / 3., 0.], [5. / 3., 1.], [2., 67.]],
    ])?;
    emit(&kernel, "between-samples", &between_samples, unit, box_of(0., -1., 1., 1.))?;
    let collapsed = polynomial(&[&[[0., 0.], [0., 0.]], &[[0.5, 0.], [0.5, 0.]], &[[1., 0.], [1., 1.]]])?;
    emit(&kernel, "collapsed-edge", &collapsed, unit, box_of(-1., 0., 1., 1.))?;
    let new_edge = polynomial(&[&[[0., 0.], [0., 1.]], &[[0.5, 0.], [0.5, 2.]], &[[1., 0.], [1., 4.]]])?;
    emit(&kernel, "new-collapsed-edge", &new_edge, unit, box_of(-1., 0., 1., 1.))?;
    for (key, x, z) in [("c0-fold", 0., 0.), ("c0-crease", 2., 1.)] {
        let rows = [[0., 0.], [1., 0.], [x, z]].map(|[x, z]|
            vec![CPoint::from_point(Vec3::new(x, 0., z)), CPoint::from_point(Vec3::new(x, 1., z))]);
        let sheet = surface(rows.into(), 1, 1, vec![0., 0., 1., 2., 2.], clamped(1), false)?;
        emit(&kernel, key, &sheet, box_of(0., 0., 0.9, 1.), wide)?;
    }

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let rows = [[1., 0., 1.], [1., 1., w], [0., 1., 1.], [-1., 1., w], [-1., 0., 1.]];
    let rational = surface(rows.map(|[x, y, w]| vec![CPoint::new(x * w, y * w, 0., w),
        CPoint::new(x * w, y * w, w, w)]).into(), 2, 1,
        vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.], clamped(1), true)?;
    emit(&kernel, "rational-cylinder", &rational, unit, box_of(-0.25, 0., 1.25, 1.))?;
    let rows = [1., 0.5].into_iter().enumerate().map(|(i, w)| vec![
        CPoint::new(i as f64 * w, 0., 0., w), CPoint::new(i as f64 * w, w, 0., w),
    ]).collect();
    let rational = surface(rows, 1, 1, clamped(1), clamped(1), true)?;
    emit(&kernel, "rational-weight", &rational, unit, box_of(0., 0., 2.1, 1.))?;

    let affine = polynomial(&[&[[0., 0.], [0., 1.]], &[[1., 0.], [1., 1.]]])?;
    emit(&kernel, "ulp-cut", &affine, unit, box_of(0., 0., 5.000000000000002, 2.))?;
    let scale = 1e80;
    let huge = polynomial(&[&[[0., 0.], [0., scale]], &[[scale, 0.], [scale, scale]]])?;
    emit(&kernel, "overflow", &huge, unit, wide)?;

    let curve = crv_basic::Curve::new(vec![CPoint::from_point(Vec3::ZERO),
        CPoint::from_point(Vec3::new(0.5, 0., 0.)), CPoint::from_point(Vec3::new(2., 1., 0.))],
        2, clamped(2))?;
    let extrusion = SurfOfExtrusion::create_canonical(&kernel, Curve::from(BSplineCurve::from_nurb(curve, 3, false)),
        Vec3::Y)?;
    let extrusion = Surface::from(extrusion);
    emit(&kernel, "extrusion-short", &extrusion, unit, box_of(-0.4, 0., 1., 1.))?;
    emit(&kernel, "extrusion-fold", &extrusion, unit, box_of(-0.6, 0., 1., 1.))?;

    let mut line = Line::from_points(Vec3::ZERO, Vec3::new(1., 0., 1.), 3);
    line.make_nurb()?;
    let revolved = Surface::from(SurfOfRevolution::create_canonical(&kernel, Curve::from(line), Vec3::ZERO, Vec3::Z, false)?);
    let natural = revolved.step_uv_domain();
    let h = 0.02 * (natural.v_max() - natural.v_min());
    emit(&kernel, "revolution-rim", &revolved, natural,
        box_of(natural.u_min(), natural.v_min(), natural.u_max(), natural.v_max() + h))?;
    emit(&kernel, "revolution-apex", &revolved, natural,
        box_of(natural.u_min(), natural.v_min() - h, natural.u_max(), natural.v_max()))?;
    Ok(())
}

fn clamped(degree: usize) -> Vec<f64> {
    [vec![0.; degree + 1], vec![1.; degree + 1]].concat()
}

fn polynomial(rows: &[&[[f64; 2]]]) -> Result<Surface> {
    let (p, q) = (rows.len() - 1, rows[0].len() - 1);
    surface(rows.iter().map(|row| row.iter().map(|&[x, y]| CPoint::from_point(Vec3::new(x, y, 0.))).collect()).collect(),
        p, q, clamped(p), clamped(q), false)
}

fn surface(rows: Vec<Vec<CPoint>>, p: usize, q: usize, u: Vec<f64>, v: Vec<f64>, rational: bool) -> Result<Surface> {
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(rows, p, q, u, v)?, rational)))
}

fn emit(k: &Kernel, key: &str, surface: &Surface, natural: Extent2d, domain: Extent2d) -> Result<()> {
    match certify_no_fold(k, surface, &natural, &domain)? {
        FoldCertificate::Proved => println!("{key}\t1"),
        FoldCertificate::NotProved { uv, reason } => {
            let reason = match reason {
                NotProvedReason::DomainNotFinite => 1,
                NotProvedReason::NormalZero | NotProvedReason::Precision | NotProvedReason::GeneratorTurnsOrVanishes => 2,
                NotProvedReason::TurnBackAcrossSide => 3,
                NotProvedReason::TurnBackAcrossKnot => 4,
                NotProvedReason::WeightNotPositive => 5,
                NotProvedReason::NotFinite => 6,
                NotProvedReason::AnalyticTurnsBack => 7,
                NotProvedReason::AnalyticVanishes => 8,
                _ => 9,
            };
            println!("{key}\t0\t{reason}\t{:.17e}\t{:.17e}", uv.x, uv.y);
        }
    }
    Ok(())
}
