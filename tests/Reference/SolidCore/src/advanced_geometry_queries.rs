use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_adv::p1::{Continuity, CurveEnd};
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::crv_geom::ToleranceKind;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_adv::p3::{ExtendContinuity, create_skin_srf, create_swung_srf,
    create_trans_sweep_srf, extend_by_param_dist, grid_pts_normals};
use solidcore::nurbs::srf_basic::{Direction, Surface};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let arc = Curve::new(vec![CPoint::new(1., 0., 0., 1.), CPoint::new(s, s, 0., s), CPoint::new(0., 1., 0., 1.)],
        2, vec![0., 0., 0., 1., 1., 1.])?;
    let corner = Curve::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(1., 2., 0., 2.),
        CPoint::new(1., 0., 0., 1.), CPoint::new(4., -2., 0., 2.), CPoint::new(3., 2., 0., 1.)],
        2, vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.])?;
    for (key, side) in [("advanced-homogeneous-left", Side::Right), ("advanced-homogeneous-right", Side::Left)] {
        print_row(key, corner.derivs_at_knot(0.5, side, 4)?.into_iter().flat_map(|p| p.to_array()));
    }
    let zero = Curve::new(vec![CPoint::new(2., 1., 0., 1.), CPoint::new(0., 1., 0., -1.)], 1, vec![0., 0., 1., 1.])?;
    print_row("advanced-homogeneous-zero", zero.eval_pt(0.5, Side::Left)?.to_array());
    let sampled = arc.eval_even_spaced_pts(0., 1., 8, 1e-6)?;
    print_row("advanced-equal-chords", sampled.params.into_iter().zip(sampled.points).flat_map(|(t, p)| [t, p.x, p.y, p.z]));
    let parabola = Curve::new(vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0.5, 0., 0., NOW),
        CPoint::new(1., 1., 0., NOW)], 2, vec![0., 0., 0., 1., 1., 1.])?;
    print_row("advanced-acceleration", [arc.max_2nd_deriv()?, corner.max_2nd_deriv()?, parabola.max_2nd_deriv()?]);
    for (key, curve, t, offset) in [("advanced-offset-arc", &arc, 0.37, 0.5),
        ("advanced-offset-parabola", &parabola, 0.3, -0.2)] {
        let (first, second) = curve.planar_offset_derivs(t, offset, Vec3::new(0., 0., 1.), Side::Left)?;
        print_row(key, first.to_array().into_iter().chain(second.to_array()));
    }

    let line = Curve::new((0..4).map(|i| CPoint::new(f64::from(i), 0., 0., NOW)).collect(),
        3, vec![0., 0., 0., 0., 1., 1., 1., 1.])?;
    for (key, continuity) in [("advanced-curve-tangent", Continuity::G1), ("advanced-curve-reflection", Continuity::G2),
        ("advanced-curve-natural", Continuity::Cmax)] {
        let lengthened = line.extend_by_dist_at_depth(0.5, ToleranceKind::Relative, CurveEnd::End, continuity, 0)?;
        let retimed = line.extend_by_param_dist_at_depth(-0.4, CurveEnd::Start, continuity, 0)?;
        let (_, end) = lengthened.param_bounds();
        let (start, _) = retimed.param_bounds();
        print_row(key, [lengthened.eval(end, Side::Left)?.x, lengthened.eval(0.4, Side::Left)?.x,
            start, retimed.eval(0.4, Side::Left)?.x]);
    }

    let branch = |offset| Curve::new(vec![CPoint::new(2., 0., offset * 2., 2.), CPoint::new(1., 0., offset + 2., 1.)],
        1, vec![0., 0., 1., 1.]);
    let profile = branch(0.)?;
    let swung = create_swung_srf(&profile, &arc, 1.5)?;
    let translated = create_trans_sweep_srf(&arc, &profile)?;
    for (key, chart) in [("advanced-swung", &swung), ("advanced-translated", &translated)] {
        print_row(key, chart.cpts().iter().flatten().flat_map(|p| {
            let q = p.to_euclid(); [q.x, q.y, q.z, p.w]
        }));
    }
    let grid = grid_pts_normals(&translated, &[0., 0.17, 1.], &[0., 0.4, 0.7, 1.], Side::Left, Side::Left)?;
    print_row("advanced-grid-rational", grid.points.iter().flatten().zip(grid.normals.iter().flatten())
        .flat_map(|(p, n)| [p.x, p.y, p.z, n.x, n.y, n.z]));

    let knots = vec![0., 0., 1., 1.];
    let pole = Surface::new(vec![vec![CPoint::new(1., 0., 0., NOW), CPoint::new(1., 1., 0., NOW)],
        vec![CPoint::new(0., 0., 1., NOW), CPoint::new(0., 0., 1., NOW)]], 1, 1, knots.clone(), knots.clone())?;
    let grid = grid_pts_normals(&pole, &[0., 0.3, 1.], &[0., 0.6, 1.], Side::Left, Side::Left)?;
    print_row("advanced-grid-pole", grid.points.iter().flatten().zip(grid.normals.iter().flatten())
        .flat_map(|(p, n)| [p.x, p.y, p.z, n.x, n.y, n.z]));
    let plane = Surface::new(vec![vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0., 1., 0., NOW)],
        vec![CPoint::new(1., 0., 0., NOW), CPoint::new(1., 1., 0., NOW)]], 1, 1, knots.clone(), knots.clone())?;
    for (key, end, requested, continuity) in [("advanced-surface-tangent", CurveEnd::Start, -0.25, ExtendContinuity::G1),
        ("advanced-surface-reflection", CurveEnd::End, 1.25, ExtendContinuity::G2),
        ("advanced-surface-natural", CurveEnd::End, 1.25, ExtendContinuity::Cmax),
        ("advanced-surface-ruled", CurveEnd::Start, -0.25, ExtendContinuity::G1R)] {
        let patch = extend_by_param_dist(&plane, requested, Direction::U, end, continuity)?;
        let chart = patch.parameter_bounds();
        print_row(key, [chart.ul, chart.ur].into_iter().chain(patch.eval(0.3, 0.6, Side::Left, Side::Left)?.to_array()));
    }

    for (key, axis) in [("advanced-skin-u", Direction::U), ("advanced-skin-v", Direction::V)] {
        let mut sections = (0..4).map(|i| {
            let z = f64::from(i);
            Curve::new(vec![CPoint::new(0., 0., z, NOW), CPoint::new(1., 0.1*z, z, NOW)], 1, knots.clone())
        }).collect::<Result<Vec<_>, _>>()?;
        let skin = create_skin_srf(&mut sections, true, false, 2, axis, 0.)?;
        let mut row = Vec::new();
        for (u, v) in [(0., 0.), (0.2, 0.4), (0.7, 0.3), (1., 1.)] {
            row.extend(skin.eval(u, v, Side::Left, Side::Left)?.to_array());
        }
        print_row(key, row);
    }
    Ok(())
}
