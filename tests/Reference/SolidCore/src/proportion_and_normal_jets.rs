use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_adv::p1::CurveEnd;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{CPoint, NOW};
use solidcore::nurbs::srf_adv::p2::eval_pt_normal_deriv;
use solidcore::nurbs::srf_basic::Surface;
use solidcore_ops::curve::{extend_curve, CurveEndAt, CurveExtension};
use solidcore_record::brep::Curve as CurveRecord;

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let line = poly(&[[0., 0., 0.], [10., 0., 0.]])?;
    let straight = poly(&[[0., 0., 0.], [1., 0., 0.], [3., 0., 0.], [6., 0., 0.]])?;
    let cubic = poly(&[[0., 0., 0.], [2., 3., 0.], [6., 3., 0.], [9., 0., 0.]])?;
    let hook = poly(&[[0., 0., 0.], [10., 0., 0.], [10., 0.1, 0.], [9., 0.1, 0.]])?;
    let long = poly(&[[0., 0., 0.], [200., 300., 0.], [600., 300., 100.], [900., 0., 0.]])?;
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let arc = Curve::new(vec![CPoint::new(1., 0., 0., 1.), CPoint::new(s, s, 0., s), CPoint::new(0., 1., 0., 1.)],
        2, vec![0., 0., 0., 1., 1., 1.])?;
    for (key, curve, distance, end) in [
        ("proportion-line", &line, 5., CurveEnd::End),
        ("proportion-straight", &straight, 3., CurveEnd::End),
        ("proportion-cubic-end", &cubic, 3., CurveEnd::End),
        ("proportion-cubic-start", &cubic, 2., CurveEnd::Start),
        ("proportion-hook-small", &hook, 0.5, CurveEnd::End),
        ("proportion-hook-large", &hook, 3., CurveEnd::End),
        ("proportion-arc-start", &arc, 1., CurveEnd::Start),
        ("proportion-arc-end", &arc, 1., CurveEnd::End),
    ] {
        let (extended, length) = curve.extend_keeping_proportion(distance, end)?;
        print_row(key, [length].into_iter().chain(extended.cpts().iter().flat_map(|p| p.to_euclid().to_array())));
    }
    let point = poly(&[[1., 1., 1.], [1., 1., 1.]])?;
    print_row("proportion-refusals", [line.extend_keeping_proportion(0., CurveEnd::End).is_err(),
        point.extend_keeping_proportion(1., CurveEnd::End).is_err(), long.extend_keeping_proportion(1e-6, CurveEnd::Start).is_err(),
        long.extend_keeping_proportion(1e-6, CurveEnd::End).is_err()].map(|flag| f64::from(u8::from(flag))));

    let line = CurveRecord::Spline { knots: vec![0., 0., 1., 1.], points: vec![[0.; 3], [10., 0., 0.]] };
    for (key, style) in [("extension-natural", CurveExtension::Natural), ("extension-linear", CurveExtension::Linear),
        ("extension-proportion", CurveExtension::Proportion)] {
        let CurveRecord::Spline { points, .. } = extend_curve(&line, CurveEndAt::Both, 2., style)? else {
            return Err("expected a polynomial spline".into());
        };
        print_row(key, [points[0][0], points[points.len() - 1][0]]);
    }

    let uv = vec![0., 0., 1., 1.];
    let surface = |height| Surface::new(vec![vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0., 1., 0., NOW)],
        vec![CPoint::new(1., 0., 0., NOW), CPoint::new(1., 1., height, NOW)]], 1, 1, uv.clone(), uv.clone());
    let plane = surface(0.)?;
    let saddle = surface(1.)?;
    let cylinder = Surface::new(arc.cpts().iter().map(|p| vec![*p,
        CPoint::weighted(p.to_euclid() + Vec3::new(0., 0., 2.), p.w)]).collect(),
        2, 1, arc.knots().to_vec(), uv.clone())?;
    let fold = Surface::new(vec![vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0., 1., 0., NOW)],
        vec![CPoint::new(1., 0., 0., NOW), CPoint::new(1., 1., 1., NOW)],
        vec![CPoint::new(2., 0., 0., NOW), CPoint::new(2., 1., 0.25, NOW)]], 1, 1,
        vec![0., 0., 0.5, 1., 1.], uv.clone())?;
    // Native sides refer to the knot's position within the selected span.
    for (key, chart, u, side) in [("normal-jet-plane", &plane, 0.3, Side::Left),
        ("normal-jet-saddle", &saddle, 0.3, Side::Left), ("normal-jet-cylinder", &cylinder, 0.3, Side::Left),
        ("normal-jet-fold-left", &fold, 0.5, Side::Right), ("normal-jet-fold-right", &fold, 0.5, Side::Left)] {
        let jet = eval_pt_normal_deriv(chart, u, 0.6, side, Side::Left)?;
        print_row(key, [jet.nu, jet.nv, jet.nuu, jet.nuv, jet.nvv].into_iter().flat_map(|v| v.to_array()));
    }
    let singular = Surface::new(vec![vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0., 1., 0., NOW)]; 2],
        1, 1, uv.clone(), uv)?;
    print_row("normal-jet-singular", [f64::from(u8::from(eval_pt_normal_deriv(&singular, 0.3, 0.6, Side::Left, Side::Left).is_err()))]);
    Ok(())
}

fn poly(points: &[[f64; 3]]) -> solidcore::error::Result<Curve> {
    let degree = points.len() - 1;
    let knots = vec![0.; degree + 1].into_iter().chain(vec![1.; degree + 1]).collect();
    Curve::new(points.iter().map(|&[x, y, z]| CPoint::new(x, y, z, NOW)).collect(), degree, knots)
}
