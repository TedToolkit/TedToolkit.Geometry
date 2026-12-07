use std::error::Error;

use solidcore::{Kernel, Vec3};
use solidcore::curve::curve::Curve;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::crv_basic::{ConicType, Curve as NurbCurve};
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::spiral::{Hand, SpiralSpec, approx_spiral};
use solidcore::nurbs::srf_basic::Direction;
use solidcore::nurbs::srf_common::{CylCone, cyl_cone};
use solidcore::primitive::api_curves::{HelixParams, create_helix};

use super::{portable_sweep_faces::print_row, standalone_spline_construction::emit_surface};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let base = CylCone {
        center: Vec3::new(3., -2., 4.),
        x: Vec3::new(0., 1., 0.),
        y: Vec3::new(-0.6, 0., 0.8),
        rb: 3.,
        rt: 3.,
        start: 20.,
        end: 20.,
        h: 7.,
    };
    let cones = [
        ("full-cylinder", base, ConicType::Quintic, Direction::U),
        ("frustum", CylCone { rt: 1.5, start: -30., end: 220., h: -5., ..base }, ConicType::Quartic, Direction::V),
        ("top-apex", CylCone { rt: 0., start: 315., end: 90., ..base }, ConicType::Quadratic, Direction::U),
        ("base-apex", CylCone { rb: 1e-7, start: 15., end: 195., ..base }, ConicType::Quintic, Direction::V),
    ];
    for (key, conic, degree, axis) in cones {
        emit_surface(&k, &format!("conic-patch-{key}"), BSplineSurface::from_nurb(cyl_cone(&conic, degree, axis)?, false))?;
    }
    print_row("conic-patch-refusals", [
        cyl_cone(&CylCone { rb: 0., rt: 0., ..base }, ConicType::Quadratic, Direction::U).is_err(),
        cyl_cone(&base, ConicType::Quadratic, Direction::UV).is_err(),
        cyl_cone(&CylCone { y: base.x, ..base }, ConicType::Quadratic, Direction::U).is_err(),
    ].map(number));

    let spiral = SpiralSpec {
        height: 10.,
        rad0: 2.,
        rad1: 2.,
        num_turns: 5.,
        hand: Hand::Right,
        num_points: 0,
        tol: 1e-3,
    };
    let spirals = [
        ("adaptive", spiral),
        ("fixed-right", SpiralSpec { num_points: 9, ..spiral }),
        ("fixed-left", SpiralSpec { num_points: 9, hand: Hand::Left, ..spiral }),
        ("two-sites", SpiralSpec { num_turns: 1e-4, num_points: 2, rad1: 4., ..spiral }),
        ("apex", SpiralSpec { rad0: -5e-8, rad1: 3., num_turns: 1.5, tol: 5e-5, ..spiral }),
        ("limit", SpiralSpec { num_turns: 124., tol: 1e-9, ..spiral }),
    ];
    for (key, spec) in spirals {
        let fit = approx_spiral(&spec).map_err(|err| format!("{key}: {err:?}"))?;
        emit_spiral(key, &fit.curve, fit.num_points, fit.tol)?;
    }
    print_row("spiral-refusals", [
        approx_spiral(&SpiralSpec { height: 0., ..spiral }).is_err(),
        approx_spiral(&SpiralSpec { rad0: -1., ..spiral }).is_err(),
        approx_spiral(&SpiralSpec { rad0: 0., rad1: 5e-8, ..spiral }).is_err(),
        approx_spiral(&SpiralSpec { num_turns: 0., ..spiral }).is_err(),
        approx_spiral(&SpiralSpec { num_turns: 1e-4, ..spiral }).is_err(),
    ].map(number));

    let helix = Curve::from(create_helix(&HelixParams {
        origin: Vec3::new(5., -7., 2.),
        height: 10.,
        radius_start: 2.,
        radius_end: 3.,
        num_turns: 2.5,
        right_handed: false,
        tolerance: 0.002,
    })?);
    let mut row = Vec::new();
    for t in [0., 0.193, 0.4, 0.823, 1.] {
        for p in &helix.evaluate(&k, t, 1, t == 1., false)?[..2] {
            row.extend([p.x, p.y, p.z]);
        }
    }
    print_row("spiral-world-helix", row);
    Ok(())
}

fn number(flag: bool) -> f64 { u8::from(flag) as f64 }

fn emit_spiral(key: &str, curve: &NurbCurve, reported_sites: i64, deviation: f64) -> Result<(), Box<dyn Error>> {
    let mut row = vec![curve.degree() as f64, curve.cpts().len() as f64, reported_sites as f64, deviation];
    for t in [0., 0.067, 0.193, 0.4, 0.53, 0.823, 1.] {
        let p = curve.eval(t, Side::Left)?;
        row.extend([p.x, p.y, p.z]);
    }
    for t in [0., 1.] {
        let d = curve.derivs(t, Side::Left, 1)?;
        row.extend([d[1].x, d[1].y, d[1].z]);
    }
    print_row(&format!("spiral-{key}"), row);
    Ok(())
}
