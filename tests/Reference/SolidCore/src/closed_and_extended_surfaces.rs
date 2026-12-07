use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_adv::p1::CurveEnd;
use solidcore::nurbs::crv_basic::{Boundary, Curve};
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_adv::p1::{SkinDerivs, SkinSpineOptions, create_skin_spine,
    cross_boundary_derivs_vector_field, offset_get_max_deriv};
use solidcore::nurbs::srf_adv::p3::{ExtendContinuity, create_skin_srf, extend_by_param_dist};
use solidcore::nurbs::srf_basic::{Direction, Surface};

use super::portable_sweep_faces::print_row;

const PATH: [[f64; 2]; 5] = [[0., 0.], [2., 0.], [3.2, 1.], [0.5, 2.3], [0., 0.]];

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (key, dir, rational) in [("closed-skin-u", Direction::U, false),
        ("closed-skin-v", Direction::V, true)] {
        let mut sections = PATH.iter().enumerate().map(|(i, &[x, y])| {
            let two = if rational { 0.9 + 0.04 * (i % 4) as f64 } else { NOW };
            Curve::new(vec![CPoint::from_point(Vec3::new(x, y, 0.)), CPoint::weighted(Vec3::new(x + 0.2, y, 1.), two)],
                1, unit_knots())
        }).collect::<Result<Vec<_>, _>>()?;
        // The rational loft must carry weights on every point, including those of unit weight.
        if rational {
            for section in &mut sections {
                section.cpts_mut()[0].w = 1.;
            }
        }
        let skin = create_skin_srf(&mut sections, true, true, 3, dir, 0.)?;
        let loft_u = dir == Direction::U;
        let knots = if loft_u { skin.u_knots() } else { skin.v_knots() };
        print_row(&format!("{key}-knots"), knots.iter().copied());
        let mut values = Vec::new();
        for (t, across) in [(0., 0.42), (0.19, 0.25), (0.49, 0.7), (0.82, 1.), (1., 0.42)] {
            let (u, v) = if loft_u { (t, across) } else { (across, t) };
            let grid = skin.derivs(u, v, Side::Left, Side::Left, true, 1, 1)?;
            let tangent = if loft_u { grid[1][0] } else { grid[0][1] };
            values.extend(grid[0][0].to_array());
            values.extend(tangent.to_array());
        }
        print_row(key, values);
    }

    for (key, dir, end, parameter, continuity, rational) in [
        ("staged-tangent-u", Direction::U, CurveEnd::Start, -1.8, ExtendContinuity::G1, false),
        ("staged-reflection-v", Direction::V, CurveEnd::End, 2.6, ExtendContinuity::G2, false),
        ("staged-rational-u", Direction::U, CurveEnd::End, 2.35, ExtendContinuity::G2, true),
    ] {
        let chart = patch(rational)?;
        let extended = extend_by_param_dist(&chart, parameter, dir, end, continuity)?;
        let bounds = extended.parameter_bounds();
        let start = end == CurveEnd::Start;
        let mut row = vec![bounds.ul, bounds.ur, bounds.vb, bounds.vt];
        for (u, v) in [(0.14, 0.2), (0.7, 0.8)] {
            row.extend(extended.eval(u, v, Side::Left, Side::Left)?.to_array());
        }
        let old_end = if start { 0. } else { 1. };
        for fraction in [0.21, 0.63, 1.] {
            let outside = old_end + fraction * (parameter - old_end);
            let (u, v) = if dir == Direction::U { (outside, 0.4) } else { (0.4, outside) };
            row.extend(extended.eval(u, v, Side::Left, Side::Left)?.to_array());
        }
        print_row(key, row);
    }

    let curved = patch(true)?;
    for (key, distance) in [("offset-partials-positive", 0.55), ("offset-partials-negative", -0.25)] {
        let m = offset_get_max_deriv(&curved, distance)?;
        print_row(key, [m.muu, m.muv, m.mvv]);
    }
    let source = Curve::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0., 1.5, 0., 1.5)], 1, unit_knots())?;
    let field = line(Vec3::X, Vec3::new(2., 0., 1.))?;
    for (key, side) in [("derivative-strip-left", Boundary::Left), ("derivative-strip-top", Boundary::Top)] {
        let strip = cross_boundary_derivs_vector_field(&source, &field, side)?;
        print_row(key, strip.cpts().iter().flatten().flat_map(|p| p.to_array()));
    }
    let mismatched = Curve::new(field.cpts().to_vec(), 1, vec![0., 0., 2., 2.])?;
    print_row("derivative-strip-mismatch", [f64::from(u8::from(cross_boundary_derivs_vector_field(&source, &mismatched, Boundary::Left).is_err()))]);

    let spine = line(Vec3::ZERO, Vec3::new(0., 0., 2.))?;
    for (key, derivs, degree, dir) in [("spine-skin-none", SkinDerivs::None, 2, Direction::V),
        ("spine-skin-ends", SkinDerivs::Ends, 3, Direction::U), ("spine-skin-all", SkinDerivs::All, 3, Direction::U)] {
        let mut sections = (0..3).map(|i| line(Vec3::new(0., 0., f64::from(i)), Vec3::new(1., 0., f64::from(i))))
            .collect::<Result<Vec<_>, _>>()?;
        let options = SkinSpineOptions { make_compatible: false, align: None, derivs, degree, dir };
        let surface = create_skin_spine(&mut sections, &spine, &[0., 0.5, 1.], &options)?;
        let mut row = Vec::new();
        for (t, x) in [(0.12, 0.3), (0.5, 0.8), (0.92, 0.7)] {
            let (u, v) = if dir == Direction::U { (t, x) } else { (x, t) };
            let grid = surface.derivs(u, v, Side::Left, Side::Left, true, 1, 1)?;
            row.extend(grid[0][0].to_array());
            row.extend(if dir == Direction::U { grid[1][0] } else { grid[0][1] }.to_array());
        }
        print_row(key, row);
    }
    Ok(())
}

fn unit_knots() -> Vec<f64> { vec![0., 0., 1., 1.] }

fn line(a: Vec3, b: Vec3) -> solidcore::error::Result<Curve> {
    Curve::new(vec![CPoint::from_point(a), CPoint::from_point(b)], 1, unit_knots())
}

fn patch(rational: bool) -> solidcore::error::Result<Surface> {
    let net = (0..4).map(|i| (0..3).map(|j| {
        let (x, y) = (f64::from(i), f64::from(j));
        let z = 0.15*x*x + 0.12*x*y + 0.07*y*y;
        CPoint::weighted(Vec3::new(x, y, z), if rational { 1. + 0.02 * (x+y) } else { NOW })
    }).collect()).collect();
    Surface::new(net, 2, 2, vec![0., 0., 0., 0.5, 1., 1., 1.], vec![0., 0., 0., 1., 1., 1.])
}
