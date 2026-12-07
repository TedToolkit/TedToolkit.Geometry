pub use solidcore::{blend, curve, error, geom, math, nurbs, Result, SolidError};

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/heal/stitch/bounds.rs"]
#[allow(dead_code)]
mod bounds;

use solidcore::{
    Kernel, Point2, Vec3,
    curve::{conic::{Conic, ConicType}, curve::Curve, line::Line},
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};

fn main() -> Result<()> {
    let k = Kernel::default();
    let u = [0., 1.];
    let knots = vec![0., 0., 1./16., 1./8., 3./16., 1., 1.];
    let x = [0., 1./16., 1./8., 3./16., 1.];
    let flat = spline(1, x.iter().map(|&x| cp(x, 0., NOW)).collect(), knots.clone())?;
    let bump = spline(1, x.iter().enumerate().map(|(i, &x)| cp(x, if i == 2 { 1. } else { 0. }, NOW)).collect(), knots)?;
    emit("bump", &[bounds::curves(&flat, u, &bump, u)?,
        bounds::curve_to_point(&bump, &Extent1d::from_min_max(0., 1.), Vec3::ZERO)?,
        bounds::point_at_curve(Vec3::new(1./8., 0., 0.), &bump, 1./8.)?, bounds::curve_cover(&bump, 0., 1., 4)?.len() as f64]);

    let rational = spline(2, vec![cp(0., 0., 1.), cp(1., 2., 2.), cp(1., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?;
    let line = Curve::from(Line::from_points(Vec3::ZERO, Vec3::X, 3));
    emit("rational", &[bounds::curves(&rational, u, &line, u)?,
        bounds::point_at_curve(Vec3::new(0.5, 0., 0.), &rational, 0.5)?, bounds::curves(&rational, u, &rational, u)?]);

    let forward = spline(1, vec![cp(0., 0., NOW), cp(1., 0., NOW)], vec![0., 0., 1., 1.])?;
    let reverse = spline(1, vec![cp(1., 0., NOW), cp(0., 0., NOW)], vec![0., 0., 1., 1.])?;
    emit("reversed", &[bounds::curves(&forward, [0.25, 0.75], &reverse, [0.75, 0.25])?,
        bounds::point_at_curve(Vec3::ZERO, &forward, 0.75)?,
        f64::from(u32::from(bounds::curves(&forward, [-0.1, 0.75], &reverse, [0.75, 0.25]).is_err()))]);

    emit("point-tiny", &[bounds::points(Vec3::ZERO, Vec3::ZERO)?,
        bounds::points(Vec3::ZERO, Vec3::new(1e-200, 0., 0.))?,
        bounds::points(Vec3::ZERO, Vec3::new(f64::from_bits(1), 0., 0.))?,
        bounds::points(Vec3::ZERO, Vec3::new(1e300, 0., 0.))?,
        f64::from(u32::from(bounds::points(Vec3::new(-f64::MAX, 0., 0.), Vec3::new(f64::MAX, 0., 0.)).is_err()))]);

    let delta = 1. / 8_388_608.;
    let a = Curve::from(Conic::new(ConicType::Ellipse, 2., 1.));
    let mut b = Conic::new(ConicType::Ellipse, 2. + delta, 1.);
    b.transform_2d(0., Point2::new(0., delta));
    emit("conic-coefficients", &[bounds::curves(&a, [-1., 3.], &Curve::from(b), [-1., 3.])?,
        bounds::curves(&a, [-1., 3.], &a, [-1., 3.])?]);

    for (name, kind, lo, hi) in [
        ("conic-ellipse", ConicType::Ellipse, -1., 3.), ("conic-hyperbola", ConicType::Hyperbola, -0.9, 0.9),
        ("conic-parabola", ConicType::Parabola, -5., 5.), ("conic-line", ConicType::Line, -5., 5.),
    ] {
        let mut c = Conic::new(kind, 2., 0.5);
        c.transform_2d(0.7, Point2::new(3., -1.));
        let curve = Curve::from(c);
        let mut row = vec![lo, hi, bounds::curve_to_point(&curve, &Extent1d::from_min_max(lo, hi), Vec3::ZERO)?];
        for t in 0..=16 {
            let point = curve.evaluate_point(&k, lo + (hi - lo) * f64::from(t) / 16.)?;
            row.extend([point.x, point.y]);
        }
        row.push(bounds::curve_cover(&curve, lo, hi, 37)?.len() as f64);
        emit(name, &row);
    }
    Ok(())
}

fn cp(x: f64, y: f64, weight: f64) -> CPoint { CPoint::new(x, y, 0., weight) }

fn spline(degree: usize, controls: Vec<CPoint>, knots: Vec<f64>) -> Result<Curve> {
    Ok(Curve::from(BSplineCurve::from_nurb(Nurb::new(controls, degree, knots)?, 3, false)))
}

fn emit(name: &str, row: &[f64]) {
    print!("{name}");
    for value in row { print!("\t{value:.17e}"); }
    println!();
}
