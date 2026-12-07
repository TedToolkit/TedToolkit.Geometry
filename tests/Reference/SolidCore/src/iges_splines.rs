use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::crv_basic::Curve;
use solidcore::nurbs::iges::{Entity126, Entity128, iges_126_curve, iges_128_surface};
use solidcore::nurbs::knots::Side;
use solidcore::nurbs::math::{NOW, NOZ};
use solidcore::nurbs::srf_basic::Surface;

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let valid = [0., 0., 0., 0.5, 1., 1., 1.];
    emit_curve("curve-equal", &curve(2, &valid, &[4.; 4], &curve_controls(4), [0., 1.])?)?;
    let unclamped = [0., 1., 2., 3., 4., 5., 6., 7.];
    emit_curve("curve-trim", &curve(2, &unclamped, &[1., 0.75, 1.2, 1.5, 0.8], &curve_controls(5), [2.2, 4.6])?)?;
    let junk = [-1., 0., 0., 1., 1., 2.];
    emit_curve("curve-junk", &curve(2, &junk, &[1.; 3], &curve_controls(3), [0., 1.])?)?;
    let repair = [0., 0., 0., 0., 1., 1., 1., 2., 2., 2., 2.];
    emit_curve("curve-repair", &curve(2, &repair, &curve_weights(8), &curve_controls(8), [0., 2.])?)?;
    let overfull = [0., 0., 0., 1., 1., 1., 1., 1., 2., 2., 2.];
    emit_curve("curve-overfull", &curve(2, &overfull, &[1.; 8], &curve_controls(8), [0., 2.])?)?;
    let planar: Vec<_> = curve_controls(4).into_iter().map(|p| Vec3::new(p.x, p.y, NOZ)).collect();
    emit_curve("curve-planar", &curve(2, &valid, &[1., 2., 0.001, 100.], &planar, [0.18, 0.79])?)?;

    let trim_v = [-1., -1., 0.5, 2., 2.];
    let trimmed = surface([5, 3], &unclamped, &trim_v, [2.2, 4.6], [0.1, 1.5])?;
    emit_surface("surface-trim", &trimmed)?;
    let repair_v = [0., 0., 0., 0.5, 0.5, 0.5, 1., 1., 1.];
    let repaired = surface([8, 7], &repair, &repair_v, [0., 2.], [0., 1.])?;
    emit_surface("surface-repair", &repaired)?;

    let controls = curve_controls(4);
    print_row("iges-refusals", [
        curve(0, &valid, &[1.; 4], &controls, [0., 1.]).is_err(),
        curve(18, &valid, &[1.; 4], &controls, [0., 1.]).is_err(),
        curve(2, &valid, &[1., 0.0001, 1., 1.], &controls, [0., 1.]).is_err(),
        curve(2, &valid, &[1., 101., 1., 1.], &controls, [0., 1.]).is_err(),
        curve(2, &valid, &[1.; 4], &controls, [1., 0.]).is_err(),
        curve(2, &valid[..6], &[1.; 4], &controls, [0., 1.]).is_err(),
        curve(2, &[0., 0., 0., 0.5, 0.9, 0.8, 1.], &[1.; 4], &controls, [0., 0.9]).is_err(),
        surface([5, 3], &unclamped, &trim_v, [2.2, 4.6], [0.1, 2.1]).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));
    Ok(())
}

fn curve(degree: usize, knots: &[f64], weights: &[f64], points: &[Vec3], bounds: [f64; 2])
    -> Result<Curve, solidcore::SolidError> {
    iges_126_curve(&Entity126 { k: points.len() - 1, m: degree, t: knots, w: weights, pts: points, v: bounds })
}

fn curve_controls(count: usize) -> Vec<Vec3> {
    (0..count).map(|i| {
        let t = i as f64;
        Vec3::new(t, 0.2*t*t - 0.3*t, 0.1*t + (i % 3) as f64)
    }).collect()
}

fn curve_weights(count: usize) -> Vec<f64> {
    (0..count).map(|i| 0.5 + 0.23 * i as f64).collect()
}

fn surface(counts: [usize; 2], knots_u: &[f64], knots_v: &[f64], u: [f64; 2], v: [f64; 2])
    -> Result<Surface, solidcore::SolidError> {
    let [nu, nv] = counts;
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for i in 0..nu {
        let mut row = Vec::new();
        let mut wrow = Vec::new();
        for j in 0..nv {
            let (x, y) = (i as f64, j as f64);
            row.push(Vec3::new(x + 0.1*y, y + 0.2*x, 0.3*x*x - 0.15*y*y + 0.17*x*y));
            wrow.push(1. + 0.13*x + 0.18*y);
        }
        points.push(row);
        weights.push(wrow);
    }
    iges_128_surface(&Entity128 {
        k1: nu - 1, k2: nv - 1, m1: 2, m2: 1, s: knots_u, t: knots_v, w: &weights, pts: &points, u, v,
    })
}

fn emit_curve(key: &str, curve: &Curve) -> Result<(), Box<dyn Error>> {
    emit_named_curve(&format!("iges-{key}"), curve)
}

pub(super) fn emit_named_curve(key: &str, curve: &Curve) -> Result<(), Box<dyn Error>> {
    let (start, end) = curve.param_bounds();
    let rational = curve.is_rational();
    let mut row = vec![curve.degree() as f64, curve.cpts().len() as f64,
        f64::from(u8::from(rational)), f64::from(u8::from(curve.is_3d()))];
    row.extend(curve.knots());
    for c in curve.cpts() {
        let p = c.to_euclid();
        row.extend([p.x, p.y, p.z, if c.w == NOW { 1. } else { c.w }]);
    }
    for f in [0., 0.16, 0.37, 0.64, 0.86, 1.] {
        let p = curve.eval(start + f * (end - start), Side::Left)?;
        row.extend([p.x, p.y, if curve.is_3d() { p.z } else { 0. }]);
    }
    print_row(key, row);
    Ok(())
}

fn emit_surface(key: &str, surface: &Surface) -> Result<(), Box<dyn Error>> {
    emit_named_surface(&format!("iges-{key}"), surface)
}

pub(super) fn emit_named_surface(key: &str, surface: &Surface) -> Result<(), Box<dyn Error>> {
    let idx = surface.indices();
    let domain = surface.parameter_bounds();
    let mut row = vec![idx.p as f64, idx.q as f64, (idx.n + 1) as f64, (idx.m + 1) as f64];
    row.extend(surface.u_knots());
    row.extend(surface.v_knots());
    for c in surface.cpts().iter().flatten() {
        let p = c.to_euclid();
        row.extend([p.x, p.y, p.z, if c.w == NOW { 1. } else { c.w }]);
    }
    for (pu, pv) in [(0., 0.), (0.21, 0.77), (0.64, 0.28), (1., 1.)] {
        let p = surface.eval(domain.ul + (domain.ur - domain.ul) * pu,
            domain.vb + (domain.vt - domain.vb) * pv, Side::Left, Side::Left)?;
        row.extend([p.x, p.y, p.z]);
    }
    print_row(key, row);
    Ok(())
}
