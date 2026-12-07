use std::error::Error;

use solidcore::{Kernel, Vec3};
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::nurbs::crv_fit::p1::{interp_given_params, interp_knot_vector};
use solidcore::nurbs::gordon::{NetworkRefusal, gordon};
use solidcore::nurbs::knots::KnotVector;
use solidcore::nurbs::srf_basic::{Direction, Surface};
use solidcore::nurbs::{math::CPoint, srf_tool::p1::extract_iso_crv};
use solidcore_ops::network::gordon as gordon_sheet;
use solidcore_record::brep::Curve;

use super::{portable_sweep_faces::print_row, standalone_spline_construction::{spline, emit_surface}};

const QUAD: [[f64; 3]; 4] = [[0., 0., 0.], [10., 0., 0.], [0., 10., 0.], [10., 10., 5.]];
const CUBIC: [f64; 8] = [0., 0., 0., 0., 1., 1., 1., 1.];

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    for (key, offset) in [("bilinear", [0.; 3]), ("translated", [1e5, -2e5, 3e4])] {
        let p = QUAD.map(|q| [q[0] + offset[0], q[1] + offset[1], q[2] + offset[2]]);
        let (u, v) = ([line(p[0], p[1])?, line(p[2], p[3])?], [line(p[0], p[2])?, line(p[1], p[3])?]);
        emit(&k, key, &u, &v, 1e-6)?;
        let (sheet, bound) = gordon_sheet(&[record_line(p[0], p[1]), record_line(p[2], p[3])],
            &[record_line(p[0], p[2]), record_line(p[1], p[3])])?;
        let count = [sheet.faces.len() as f64, sheet.edges.len() as f64, sheet.vertices.len() as f64, bound];
        print_row(&format!("gordon-{key}-sheet"), count);
    }

    let zs = [[0., 2., -1., 0.], [1., -2., 3., 1.]];
    let controls = |j: usize| [0, 1, 2, 3].map(|i| [10. * i as f64 / 3., 10. * j as f64, zs[j][i]]);
    let cubic = [spline(3, &controls(0), &CUBIC, &[])?, spline(3, &controls(1), &CUBIC, &[])?];
    let on = |j: usize, t: f64| {
        let s = 1. - t;
        let weights = [s * s * s, 3. * s * s * t, 3. * s * t * t, t * t * t];
        [10. * t, 10. * j as f64, zs[j].iter().zip(weights).map(|(a, b)| a * b).sum()]
    };
    let sections: Vec<_> = [0., 0.5, 1.].into_iter().map(|t| line(on(0, t), on(1, t))).collect::<Result<_, _>>()?;
    emit(&k, "cubic", &cubic, &sections, 1e-6)?;

    let grid: Vec<Vec<CPoint>> = (0..6).map(|i| (0..4).map(|j| {
        CPoint::from_point(Vec3::new(2. * i as f64, 3. * j as f64, ((i * 7 + j * 3) % 5) as f64 - 2.))
    }).collect()).collect();
    let patch = Surface::new(grid, 3, 3,
        vec![0., 0., 0., 0., 1./3., 2./3., 1., 1., 1., 1.], CUBIC.to_vec())?;
    let iso = |t, dir| extract_iso_crv(&patch, t, dir).map(|curve| BSplineCurve::from_gw_nurb(3, &curve));
    let u: Vec<_> = [0., 0.3, 0.7, 1.].into_iter().map(|v| iso(v, Direction::U)).collect::<Result<_, _>>()?;
    let v: Vec<_> = [0., 0.25, 0.6, 1.].into_iter().map(|u| iso(u, Direction::V)).collect::<Result<_, _>>()?;
    emit(&k, "multi-span", &u, &v, 1e-6)?;

    let xs = [0., 10., 25., 40., 50.];
    let (roof, shoulder) = ([0., 6., 9., 7., 5.], [0., 2., 1., 4., 5.]);
    let rail = |y, z: [f64; 5]| -> Result<BSplineCurve, Box<dyn Error>> {
        let pts: Vec<Vec3> = xs.into_iter().zip(z).map(|(x, z)| Vec3::new(x, y, z)).collect();
        let mut t = vec![0.];
        for pair in pts.windows(2) { t.push(t.last().unwrap() + (pair[1] - pair[0]).length()); }
        let width = *t.last().unwrap();
        for x in &mut t { *x /= width; }
        let knots = interp_knot_vector(&t, 3)?;
        Ok(BSplineCurve::from_gw_nurb(3, &interp_given_params(&pts, &t, &KnotVector::from_slice(&knots)?, 3)?))
    };
    let deck_u = [rail(0., roof)?, rail(10., shoulder)?];
    let section = |i: usize| spline(3, &[[xs[i], 0., roof[i]], [xs[i], 3., roof[i] + 2.],
        [xs[i], 7., shoulder[i] + 2.], [xs[i], 10., shoulder[i]]], &CUBIC, &[]);
    let deck_v = [section(0)?, section(2)?, section(4)?];
    emit(&k, "deck", &deck_u, &deck_v, 1e-3)?;
    emit(&k, "deck-coarse", &deck_u, &deck_v, 1e-2)?;

    let (a, b, c, d) = (QUAD[0], QUAD[1], QUAD[2], [10., 10., 0.]);
    let u = [line(a, b)?, line(c, d)?];
    let v = [line(a, c)?, line(b, d)?];
    let short = [v[0].clone(), line(b, [10., 5., 0.])?];
    let twice = [v[0].clone(), spline(3, &[[5., 0., 0.], [5., -4., 0.], [5., 4., 0.], [5., 10., 0.]], &CUBIC, &[])?, v[1].clone()];
    let gap = [v[0].clone(), line(b, [6., 10., 0.])?];
    let constant = [spline(1, &[a, b], &[0., 0., 1., 1.], &[2., 2.])?, u[1].clone()];
    let rational = [spline(1, &[a, b], &[0., 0., 1., 1.], &[1., 2.])?, u[1].clone()];
    let missing = gordon(&k, &u, &short, 1e-6)?.unwrap_err();
    let multiple = gordon(&k, &u, &twice, 1e-6)?.unwrap_err();
    let crossing = |failure| match failure {
        NetworkRefusal::Crossings { u, v, count } => Ok([u as f64, v as f64, count as f64]),
        _ => Err("a native crossing diagnostic was expected"),
    };
    let mut refusals = crossing(missing)?.to_vec();
    refusals.extend(crossing(multiple)?);
    let ordered = [u[1].clone(), u[0].clone()];
    let last = gordon(&k, &u, &gap, 1e-6)?.unwrap_err();
    if let NetworkRefusal::Gap { u, v, gap } = last { refusals.extend([u as f64, v as f64, gap]); }
    else { return Err(format!("unexpected endpoint diagnostic: {last:?}").into()); }
    refusals.extend([
        bit(matches!(gordon(&k, &ordered, &v, 1e-6)?, Err(NetworkRefusal::Order))),
        bit(matches!(gordon(&k, &rational, &v, 1e-6)?, Err(NetworkRefusal::Rational))),
        bit(gordon(&k, &constant, &v, 1e-6)?.is_ok()),
        bit(gordon(&k, &u[..1], &v, 1e-6).is_err()),
    ]);
    print_row("gordon-refusals", refusals);
    Ok(())
}

fn bit(value: bool) -> f64 { u8::from(value) as f64 }

fn line(a: [f64; 3], b: [f64; 3]) -> Result<BSplineCurve, Box<dyn Error>> {
    spline(1, &[a, b], &[0., 0., 1., 1.], &[])
}

fn record_line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn emit(k: &Kernel, key: &str, u: &[BSplineCurve], v: &[BSplineCurve], tol: f64) -> Result<(), Box<dyn Error>> {
    let g = gordon(k, u, v, tol)?.map_err(|r| format!("Gordon {key}: {r:?}"))?;
    let (count_u, count_v, _) = g.surface.control_points()?;
    print_row(&format!("gordon-{key}-bound"), [g.bound, count_u as f64, count_v as f64]);
    emit_surface(k, &format!("gordon-{key}"), g.surface)
}
