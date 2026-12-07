use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_basic::{ConicType, Curve};
use solidcore::nurbs::crv_offset::OffsetParam;
use solidcore::nurbs::geom::Rectangle;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_basic::{Direction, Surface};
use solidcore::nurbs::srf_common::{extrude_crv, revolved_srf};
use solidcore::nurbs::srf_offset::OffsetOptions;
use solidcore::nurbs::srf_tool::p1::insert_knot;

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let base = saddle()?;
    let condition = OffsetOptions { condition_sampling: true, ..OffsetOptions::default() };
    let mut sliver = insert_knot(&base, 0.5, 3, Direction::U)?;
    sliver = insert_knot(&sliver, 0.500001, 3, Direction::U)?;
    sliver.reparam_to_interval(Rectangle::new(20., 60., -2., 3.), Direction::UV)?;
    let subjects = [("offset-sliver-u", sliver.clone(), 0.25), ("offset-sliver-v", {
        sliver.swap_uv();
        sliver
    }, -0.25)];
    for (key, chart, distance) in subjects {
        let result = chart.offset_with(distance, 3, 3, OffsetParam::Inherited, 1e-6, 1e-4, condition)?;
        let bounds = chart.parameter_bounds();
        let sliver_mid = 0.5000005;
        let sites = if key == "offset-sliver-u" {
            [0., 0.21, 0.5, sliver_mid, 0.500001, 0.82, 1.].map(|u| (u, 0.47))
        } else {
            [0., 0.21, 0.5, sliver_mid, 0.500001, 0.82, 1.].map(|v| (0.47, v))
        };
        emit(key, &result, bounds, &sites)?;
    }

    let degree = base.offset_with(0.2, 2, 4, OffsetParam::Inherited, 1e-6, 5e-4, condition)?;
    emit("offset-explicit-degrees", &degree, base.parameter_bounds(), &REGULAR_SITES)?;
    print_row("offset-insufficient-grid-budget", [
        f64::from(u8::from(base.offset_with(0.2, 9000, 9000, OffsetParam::Inherited, 1e-6, 5e-4, condition).is_err())),
    ]);

    let normalize = OffsetOptions { normalize_extrusion_direction: true, ..OffsetOptions::default() };
    for (key, length, tilt, axis) in [
        ("offset-extrusion-long-u", 100., 1e-8, Direction::U),
        ("offset-extrusion-short-v", 0.1, 1e-8, Direction::V),
        ("offset-extrusion-oblique-v", 0.1, 1e-3, Direction::V),
    ] {
        let mut profile = Curve::new(vec![CPoint::from_point(Vec3::ZERO), CPoint::from_point(Vec3::new(1., 2., 0.)),
            CPoint::from_point(Vec3::new(3., 1., 0.)), CPoint::from_point(Vec3::new(4., 0., 0.))],
            3, cubic_knots())?;
        let mut chart = extrude_crv(&mut profile, Vec3::new(tilt, 0., 1.), length, axis)?;
        chart.reparam_to_interval(Rectangle::new(20., 60., -2., 3.), Direction::UV)?;
        let bounds = chart.parameter_bounds();
        let result = chart.offset_with(0.1, 3, 3, OffsetParam::Inherited, 1e-6, 1e-4, normalize)?;
        emit(key, &result, bounds, &REGULAR_SITES)?;
    }

    let mut line = Curve::new(vec![CPoint::from_point(Vec3::new(2., 0., 0.)), CPoint::from_point(Vec3::new(2., 0., 3.))],
        1, vec![0., 0., 1., 1.])?;
    let mut cylinder = revolved_srf(&mut line, Vec3::ZERO, Vec3::Z, 90., ConicType::Quadratic)?;
    for key in ["offset-cylinder-u", "offset-cylinder-v"] {
        let result = cylinder.offset(0.25, 3, 3, OffsetParam::Inherited, 1e-6, 1e-4)?;
        emit(key, &result, cylinder.parameter_bounds(), &REGULAR_SITES)?;
        cylinder.swap_uv();
    }
    Ok(())
}

const REGULAR_SITES: [(f64, f64); 5] = [(0., 0.), (0.21, 0.35), (0.49, 0.7), (0.82, 0.61), (1., 1.)];

fn emit(key: &str, surface: &Surface, domain: Rectangle, sites: &[(f64, f64)]) -> solidcore::error::Result<()> {
    let (p, q) = surface.degrees();
    let result = surface.parameter_bounds();
    let mut row = vec![p as f64, q as f64, result.ul, result.ur, result.vb, result.vt];
    for (u, v) in sites {
        row.extend(surface.eval(domain.ul + (domain.ur - domain.ul) * u,
            domain.vb + (domain.vt - domain.vb) * v, Side::Left, Side::Left)?.to_array());
    }
    print_row(key, row);
    Ok(())
}

fn cubic_knots() -> Vec<f64> { vec![0., 0., 0., 0., 1., 1., 1., 1.] }

fn saddle() -> solidcore::error::Result<Surface> {
    let net = (0..4).map(|i| (0..4).map(|j| {
        let (x, y) = (f64::from(i), f64::from(j));
        CPoint::new(x, y, 0.2*x*x - 0.1*y*y + 0.05*x*y, NOW)
    }).collect()).collect();
    Surface::new(net, 3, 3, cubic_knots(), cubic_knots())
}
