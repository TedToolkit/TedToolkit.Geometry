use solidcore_record::brep::Curve;
use solidcore_tess::{MeshTolerance, curve_points};

pub(super) fn run() {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let h = |x: f64, y: f64, weight: f64| [x * weight, y * weight, 0., weight];
    let arc = Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![h(10., 0., 1.), h(10., 10., w), h(0., 10., 1.)],
    };
    for chord in [0.1, 0.01, 0.001] {
        record(&format!("free-curve-arc-{chord}"), &arc, [0., 1.], MeshTolerance::chord(chord));
    }
    record("free-curve-arc-angle", &arc, [0., 1.], MeshTolerance::display(0.5));
    let line = Curve::Spline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        points: vec![[0.; 3], [5., 0., 0.], [10., 0., 0.]],
    };
    record("free-curve-line", &line, [0., 1.], MeshTolerance::display(0.01));
    record("free-curve-near-closed", &line, [0., 0.01], MeshTolerance::chord(0.2));
    let circle = Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 2., 2., 3., 3., 4., 4., 4.],
        homogeneous: vec![h(10., 0., 1.), h(10., 10., w), h(0., 10., 1.), h(-10., 10., w), h(-10., 0., 1.),
            h(-10., -10., w), h(0., -10., 1.), h(10., -10., w), h(10., 0., 1.)],
    };
    record("free-curve-circle", &circle, [0., 4.], MeshTolerance::chord(100.));
    let controls = [[10., 0., 0.], [5., 8., 1.], [-5., 8., 0.], [-10., 0., -1.], [-5., -8., 0.], [5., -8., 2.]];
    for degree in [2, 3, 5] {
        let periodic = Curve::Spline {
            knots: solidcore::nurbs::knots::periodic_uniform(controls.len(), degree).unwrap(),
            points: controls.into_iter().chain(controls[..degree].iter().copied()).collect(),
        };
        record(&format!("free-curve-periodic-{degree}-chord"), &periodic, [0., 1.], MeshTolerance::chord(0.01));
        record(&format!("free-curve-periodic-{degree}-angle"), &periodic, [0., 1.], MeshTolerance::display(0.05));
    }
    super::row("free-curve-invalid", [[1., 0.], [0., f64::NAN], [0., 0.]].map(|interval|
        f64::from(curve_points(&line, interval, MeshTolerance::chord(0.01)).is_err())));
}

fn record(key: &str, curve: &Curve, interval: [f64; 2], tolerance: MeshTolerance) {
    super::row(key, curve_points(curve, interval, tolerance).unwrap().into_iter().flatten());
}
