use solidcore::nurbs::knots::is_periodic;
use solidcore_ops::{curve::{cv_curve, move_cv, stretch_cvs, Stretch}, curve_fit::closed_cv_curve, curve_plane::CurvePlane};
use solidcore_record::brep::Curve;

const PROFILE: [[f64; 3]; 5] = [[0.; 3], [2., 0., 0.], [4., 1., 0.], [2., 3., 0.], [-1., 2., 0.]];
const NONUNIFORM: [f64; 12] = [-0.6, -0.4, -0.2, 0., 0.1, 0.4, 0.6, 0.8, 1., 1.1, 1.4, 1.6];
const MOVED: [f64; 3] = [0.3, 0.75, -0.25];
const COLLINEAR: [[f64; 3]; 4] = [[0.; 3], [1., 0., 0.], [4., 0., 0.], [6., 0., 0.]];

pub(super) fn run() {
    let open = cv_curve(&PROFILE, 3).unwrap();
    emit("cv-uniform", open.clone());
    emit("cv-reduced", cv_curve(&PROFILE[..3], 3).unwrap());
    emit("cv-line", cv_curve(&PROFILE[..2], 17).unwrap());
    let closed = closed_cv_curve(&PROFILE, 3).unwrap();
    let Curve::Spline { knots, points } = &closed else { panic!("expected periodic spline") };
    let nonuniform = Curve::Spline { knots: NONUNIFORM.to_vec(), points: points.clone() };
    let mut irregular_knots = NONUNIFORM;
    irregular_knots[4] += 0.005;
    let irregular = Curve::Spline { knots: irregular_knots.to_vec(), points: points.clone() };
    let mut wrong_tail = points.clone();
    wrong_tail[7][0] += 1.;
    let unwrapped = Curve::Spline { knots: knots.clone(), points: wrong_tail };
    let polyline = Curve::Polyline { points: vec![PROFILE[0], PROFILE[1], PROFILE[0]] };
    for (name, curve, index) in [("cv-move-open", &open, 0), ("cv-move-first", &closed, 0), ("cv-move-copy", &closed, 6),
        ("cv-move-nonuniform", &nonuniform, 7), ("cv-move-unwrapped", &unwrapped, 0), ("cv-move-irregular", &irregular, 0),
        ("cv-move-polyline", &polyline, 0)] {
        emit(name, move_cv(curve, index, MOVED).unwrap());
    }
    super::row("cv-period-tests", [is_periodic(knots, 3), is_periodic(&NONUNIFORM, 3), is_periodic(&irregular_knots, 3),
        is_periodic(&[0., 0., 0., 1., 1., 1.], 2), is_periodic(&[f64::NAN; 12], 3)].map(flag));

    let row = Curve::Polyline { points: COLLINEAR.to_vec() };
    let plane = CurvePlane { origin: [0.; 3], normal: [0., 0., 2.] };
    let delta = [0., 4., 3.];
    for (name, curve, indices, pivot, handle, how, plane) in [
        ("cv-stretch-length", &row, &[0, 1, 2, 3][..], 0, 2, Stretch::Linear, None),
        ("cv-stretch-both", &row, &[0, 1, 2, 3], 2, 1, Stretch::Linear, None),
        ("cv-stretch-uniform", &open, &[0, 2, 2], 0, 2, Stretch::None, None),
        ("cv-stretch-plane", &open, &[0, 1, 2, 3, 4], 0, 2, Stretch::Linear, Some(plane)),
        ("cv-stretch-periodic", &closed, &[0, 5, 1, 6, 2, 7, 3], 5, 7, Stretch::Linear, Some(plane)),
        ("cv-stretch-empty", &closed, &[], 5, 7, Stretch::Linear, Some(plane)),
    ] {
        emit(name, stretch_cvs(curve, indices, pivot, handle, delta, how, plane).unwrap());
    }
    let stationary = Curve::Polyline { points: vec![[0.; 3]; 3] };
    let rational = Curve::RationalSpline { knots: vec![0., 0., 1., 1.], homogeneous: vec![[0., 0., 0., 1.], [2., 0., 0., 2.]] };
    let zero_plane = CurvePlane { origin: [0.; 3], normal: [0.; 3] };
    super::row("cv-invalid", [
        cv_curve(&PROFILE[..1], 3).is_err(), cv_curve(&PROFILE, 18).is_err(),
        move_cv(&closed, 8, MOVED).is_err(), move_cv(&open, 0, [1e9 + 1., 0., 0.]).is_err(), move_cv(&rational, 0, MOVED).is_err(),
        stretch_cvs(&closed, &[0], 0, 5, delta, Stretch::Linear, None).is_err(),
        stretch_cvs(&stationary, &[0], 0, 2, delta, Stretch::Linear, None).is_err(),
        stretch_cvs(&open, &[8], 0, 2, delta, Stretch::Linear, None).is_err(),
        stretch_cvs(&open, &[1], 0, 2, delta, Stretch::Linear, Some(zero_plane)).is_err(),
        stretch_cvs(&open, &[2], 0, 2, [1e9, 0., 0.], Stretch::None, None).is_err(),
    ].map(flag));
}

fn emit(name: &str, curve: Curve) {
    let (knots, points) = match curve {
        Curve::Spline { knots, points } => (knots, points),
        Curve::Polyline { points } => (vec![], points),
        _ => panic!("expected control points"),
    };
    super::row(name, [knots.len() as f64, points.len() as f64].into_iter().chain(knots).chain(points.into_iter().flatten()));
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
