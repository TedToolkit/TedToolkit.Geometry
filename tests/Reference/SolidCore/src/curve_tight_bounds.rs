use solidcore::{Kernel, Vec3};
use solidcore::curve::{curve::Curve, hermite_curve::HermiteCurve};
use solidcore::geom::extent1d::Extent1d;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}};

pub(super) fn run() {
    let kernel = Kernel::default();
    let points = [[0., 0., 0.], [0.5e-7, 0., 1.], [1e-7, 0., 0.]];
    let knots = || vec![0., 0., 0., 1., 1., 1.];
    for (name, weight, min, max) in [
        ("polynomial", NOW, 0., 1.), ("rational", 2., 0., 1.), ("clipped", 2., 0.125, 0.375),
        ("point", NOW, 0.25, 0.25),
    ] {
        let controls = points.iter().enumerate().map(|(i, p)| {
            if weight == NOW {
                CPoint::new(p[0], p[1], p[2], NOW)
            } else {
                let w = if i == 1 { weight } else { 1. };
                CPoint::new(w * p[0], w * p[1], w * p[2], w)
            }
        }).collect();
        let curve = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 2, knots()).unwrap(), 3, false));
        capture(&kernel, name, &curve, min, max);
    }
    let hermite = Curve::from(HermiteCurve::new(Vec3::ZERO, Vec3::new(1e-7, 3., 4.),
        Vec3::new(1e-7, 4., 0.), Vec3::new(1e-7, 3., -4.), 3));
    capture(&kernel, "hermite", &hermite, 0., 1.);

    let quadratic = |points: [[f64; 3]; 3], weights: [f64; 3]| {
        let controls = points.into_iter().zip(weights).map(|(p, w)| {
            let scale = if w == NOW { 1. } else { w };
            CPoint::new(scale * p[0], scale * p[1], scale * p[2], w)
        }).collect();
        let mut curve = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 2, knots()).unwrap(), 3, false);
        curve.set_out_of_bounds_enabled(true);
        Curve::from(curve)
    };
    let polynomial = quadratic([[0., 0., 0.], [1., 0., 1.], [2., 0., 1.2]], [NOW; 3]);
    capture(&kernel, "extension", &polynomial, 0., 2.);
    capture(&kernel, "extension-only", &polynomial, 1.125, 1.75);
    let reversed = quadratic([[2., 0., 1.2], [1., 0., 1.], [0., 0., 0.]], [NOW; 3]);
    capture(&kernel, "extension-left", &reversed, -1., 1.);
    let h = std::f64::consts::FRAC_PI_8;
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let circle = quadratic([[1., 0., 0.], [1., h.tan(), 0.], [s, s, 0.]], [1., h.cos(), 1.]);
    capture(&kernel, "extension-circle", &circle, 0., 20.);
    let points = [[0., 0., 0.], [1., 0., 1.], [2., 0., 0.]];
    let rational = quadratic(points, [1., 0.5, 0.3]);
    capture(&kernel, "extension-rational", &rational, 0., 4.);
    let pole = quadratic(points, [1., 3., 1.]);
    capture(&kernel, "extension-before-pole", &pole, 0., 1.2);
    let refused = pole.calculate_tight_bounding_box(&kernel, &Extent1d::from_min_max(0., 2.)).is_err();
    super::row("curve-tight-box-extension-pole", [f64::from(refused)]);
    let hermite = Curve::from(HermiteCurve::new(Vec3::ZERO, Vec3::new(2., 0., 2.),
        Vec3::new(2., 0., 1.2), Vec3::new(2., 0., 0.4), 3));
    capture(&kernel, "extension-hermite", &hermite, 0., 2.);
}

fn capture(kernel: &Kernel, name: &str, curve: &Curve, min: f64, max: f64) {
    let bounds = curve.calculate_tight_bounding_box(kernel, &Extent1d::from_min_max(min, max)).unwrap();
    let min = bounds.min();
    let max = bounds.max();
    super::row(&format!("curve-tight-box-{name}"), [min.x, min.y, min.z, max.x, max.y, max.z]);
}
