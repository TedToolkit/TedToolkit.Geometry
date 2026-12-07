// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the plane, cone, net, and normal offset cases from offset/curve_on_surfaces.rs.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};

use solidcore::{
    Kernel, Vec3, curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}, line::Line},
    geom::{extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    offset::curve_on_surfaces::curve_on_surfaces,
    surface::{cone::Cone, offset_surface::OffsetSurface, plane::Plane, surface::Surface},
};

use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let box10 = Extent2d::from_bounds(0., 0., 10., 10.);
    let broad = Extent2d::from_bounds(-100., -100., 100., 100.);
    let plane = |origin, x, y, domain: &Extent2d| {
        Surface::from(Plane::new(origin, x, y, Vec2::new(1., 1.), domain))
    };
    let xy = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &box10);
    let xz = plane(Vec3::ZERO, Vec3::X, Vec3::Z, &box10);
    let line = |a, b| Line::create_line_segment(3, a, b, None).map(Curve::from);
    let check = |name, curve: &Curve, a: &Surface, b: &Surface, thresholds: &[f64]| -> Result<(), Box<dyn Error>> {
        let result = thresholds.iter().map(|&tol| curve_on_surfaces(&k, curve, curve.natural_interval(), [a, b], tol))
            .collect::<Result<Vec<_>, _>>()?;
        emit(name, result.into_iter().map(f64::from));
        Ok(())
    };
    check("bounded-planes", &line(Vec3::ZERO, Vec3::new(2., 0., 0.))?, &xy, &xz, &[1e-9])?;
    check("outside-plane-rect", &line(Vec3::new(9., 0., 0.), Vec3::new(10.001, 0., 0.))?,
        &xy, &xz, &[1e-6, 0.002])?;
    let off_plane = plane(Vec3::new(0., 0., 0.001), Vec3::X, Vec3::Y, &box10);
    check("second-plane-gap", &line(Vec3::ZERO, Vec3::new(2., 0., 0.))?, &xy, &off_plane, &[1e-6, 0.002])?;

    let cone = |r, alpha| Cone::new_unbounded(&k, Vec3::ZERO, Vec3::X, Vec3::Y, r, alpha, false, false).map(Surface::from);
    let circle = |z, r, a, b| Ellipse::new_circle(&k, Vec3::new(0., 0., z), Vec3::X, Vec3::Y,
        Extent1d::from_min_max(a, b), r, &EllipseOptions::default()).map(Curve::from);
    let cyl = cone(5., 0.)?;
    let station = plane(Vec3::new(0., 0., 2.), Vec3::X, Vec3::Y, &broad);
    check("cylinder-circle", &circle(2., 5., 0., 360.)?, &cyl, &station, &[1e-9])?;
    check("cylinder-off-circle", &circle(2., 5.001, 0., 360.)?, &cyl, &station, &[1e-6, 0.002])?;
    let cone30 = cone(2., 30.)?;
    let radius = 2. + 4. * 30_f64.to_radians().tan();
    let station4 = plane(Vec3::new(0., 0., 4.), Vec3::X, Vec3::Y, &broad);
    check("cone-circle", &circle(4., radius, 0., 360.)?, &cone30, &station4, &[1e-9])?;
    let apex_cone = cone(0., 30.)?;
    let slope = 30_f64.to_radians().tan();
    let near = Vec3::new(slope * 1e-4, 0., 1e-4);
    let far = Vec3::new(slope * 1e-3, 0., 1e-3);
    check("near-apex", &line(near, far)?, &apex_cone, &xz, &[1e-9])?;
    check("axis-crossing", &line(Vec3::new(-5., 0., 0.), Vec3::new(5., 0., 0.))?, &cyl, &xz, &[1.])?;

    let ring = [(1., 0., 1.), (1., 1., FRAC_1_SQRT_2), (0., 1., 1.), (-1., 1., FRAC_1_SQRT_2),
        (-1., 0., 1.), (-1., -1., FRAC_1_SQRT_2), (0., -1., 1.), (1., -1., FRAC_1_SQRT_2), (1., 0., 1.)];
    let rows = ring.iter().map(|&(x, y, w)| vec![CPoint::new(5.*x*w, 5.*y*w, 0., w),
        CPoint::new(5.*x*w, 5.*y*w, 4.*w, w)]).collect();
    let ring_net = net(rows, 2, 1, vec![0.,0.,0.,0.25,0.25,0.5,0.5,0.75,0.75,1.,1.,1.], vec![0.,0.,1.,1.])?;
    check("net-seam", &circle(2., 5., -30., 30.)?, &ring_net, &station, &[1e-6])?;
    check("net-line", &line(Vec3::new(5., 0., 1.), Vec3::new(5., 0., 3.))?, &ring_net, &cyl, &[1e-6])?;

    let fold_rows = [(0., 0.), (5., 0.), (10., 5.)].iter().map(|&(x, z)| {
        vec![CPoint::new(x, 0., z, 1.), CPoint::new(x, 10., z, 1.)]
    }).collect();
    let folded = net(fold_rows, 1, 1, vec![0.,0.,0.5,1.,1.], vec![0.,0.,1.,1.])?;
    for (name, z) in [("fold", 0.), ("fold-miss", 0.001)] {
        let points = [CPoint::new(1.,3.,0.,1.), CPoint::new(5.,5.,z,1.), CPoint::new(9.,7.,4.,1.)];
        let edge = Curve::from(BSplineCurve::from_data(3, 2, 4, 1, &points, &[0.,0.,0.5,1.,1.])?);
        check(name, &edge, &folded, &folded, &[1e-6])?;
    }

    let z = [[0., 0.3, 0.], [0.4, 1., 0.2], [0., 0.5, 0.1]];
    let knots = vec![0.,0.,0.,1.,1.,1.];
    let bump = net((0..3).map(|i| (0..3).map(|j| CPoint::new(i as f64*5., j as f64*4., 3.*z[i][j], 1.))
        .collect()).collect(), 2, 2, knots.clone(), knots.clone())?;
    let controls = (0..3).map(|j| CPoint::new(5., j as f64 * 4., 3. * (0.25*z[0][j]+0.5*z[1][j]+0.25*z[2][j]), 1.))
        .collect::<Vec<_>>();
    let iso = Curve::from(BSplineCurve::from_data(3, 2, 5, 2, &controls, &knots)?);
    let offset = Surface::from(OffsetSurface::new(&k, 1e-4, bump.clone(), true, 0)?);
    check("curved-net", &iso, &bump, &bump, &[1e-6])?;
    check("curved-offset", &iso, &bump, &offset, &[1e-3, 1e-5])?;
    Ok(())
}

fn net(rows: Vec<Vec<CPoint>>, p: usize, q: usize, u: Vec<f64>, v: Vec<f64>) -> solidcore::Result<Surface> {
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(rows, p, q, u, v)?, false)))
}
