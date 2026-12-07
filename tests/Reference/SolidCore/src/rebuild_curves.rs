use solidcore::{Kernel, curve::from_parameters::from_parameters, geom::tol::USE_DEFAULT,
    topology::brep::{p3::new_brep, p5::create_wire_edge_from_curve}};
use solidcore_ops::{Body, Error, Order, curve_fit};
use solidcore_record::brep::Curve;
use std::f64::consts::FRAC_1_SQRT_2;

const WAVE: [[f64; 3]; 6] = [[0., 0., 0.], [1., 2., 0.], [2., -1., 0.], [3., 3., 0.], [4., 0., 1.], [5., 1., 0.]];
const KNOTS: [f64; 10] = [2., 2., 2., 2., 4., 6., 8., 8., 8., 8.];

pub(super) fn run() {
    let wave = Curve::Spline { points: WAVE.to_vec(), knots: KNOTS.to_vec() };
    let constant = Curve::Spline { points: vec![[3., 4., -2.]; 6], knots: KNOTS.to_vec() };
    let arc = Curve::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.], homogeneous: vec![
        [1., 0., 0., 1.], [FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0., FRAC_1_SQRT_2], [0., 1., 0., 1.],
    ] };
    let periodic = curve_fit::closed_cv_curve(&WAVE, 3).unwrap();
    for (name, curve, degree, spans) in [("rebuild-same", &wave, 3, 3), ("rebuild-compact", &wave, 3, 1),
        ("rebuild-linear", &wave, 1, 5), ("rebuild-constant", &constant, 2, 3)] {
        emit(name, curve_fit::rebuild(curve, degree, spans));
    }
    super::row("rebuild-invalid", [
        curve_fit::rebuild(&wave, 0, 1).is_err(), curve_fit::rebuild(&wave, 1, 1).is_err(),
        curve_fit::rebuild(&wave, 3, 4094).is_err(), curve_fit::rebuild(&wave, 3, 0).is_err(),
        curve_fit::rebuild(&periodic, 3, 3).is_err(), curve_fit::rebuild(&arc, 3, 1).is_err(),
    ].map(|value| if value { 1. } else { 0. }));

    let (body, order) = wire(wave, [2.5, 7.5]);
    let line = Curve::Line { start: [0., 2., 3.], end: [1., 2., 3.] };
    let (straight, straight_order) = wire(line, [2., 5.]);
    let (rounded, rounded_order) = wire(arc, [0., 1.]);
    for (name, body, order, degree, spans, tolerance) in [
        ("edgefit-trim", &body, &order, 3, 3, 0.),
        ("edgefit-free", &body, &order, 2, 1, 5.),
        ("edgefit-refuse", &body, &order, 2, 1, 1e-6),
        ("edgefit-roundoff", &straight, &straight_order, 3, 1, 1e-9),
        ("edgefit-strict", &straight, &straight_order, 3, 1, 0.),
        ("edgefit-rational", &rounded, &rounded_order, 3, 1, 1e-3),
    ] {
        emit(name, curve_fit::edge_as_curve(body, order, 0, degree, spans, tolerance));
    }
}

fn emit(name: &str, result: solidcore_ops::Result<(Curve, f64)>) {
    match result {
        Ok((Curve::Spline { knots, points }, bound)) => super::row(name, [0., bound, knots.len() as f64, points.len() as f64]
            .into_iter().chain(knots).chain(points.into_iter().flatten())),
        Err(Error::PastTolerance { bound }) => super::row(name, [1., bound]),
        Err(Error::Unsupported(_)) => super::row(name, [2.]),
        other => panic!("{name}: {other:?}"),
    }
}

fn wire(curve: Curve, interval: [f64; 2]) -> (Body, Order) {
    let mut k = Kernel::default();
    let mut body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let definition = solidcore_convert::curve(&curve).unwrap();
    let made = from_parameters(&k, &definition, interval).unwrap();
    let edge = create_wire_edge_from_curve(&mut k, &mut body, made.curve, made.interval).unwrap();
    (Body::from_kernel(body), Order { faces: vec![], edges: vec![edge], vertices: vec![] })
}
