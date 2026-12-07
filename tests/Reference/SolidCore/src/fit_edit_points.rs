use solidcore::{Vec3, nurbs::crv_fit::p1::{param_values, ParamMethod}};
use solidcore_ops::curve_fit::{self, EndCondition};
use solidcore_record::brep::Curve;

const PROFILE: [[f64; 3]; 5] = [[0., 0., 9.], [0., 2.5, 8.8], [0., 5.2, 8.], [0., 7.6, 6.4], [0., 8.8, 4.2]];
const NEAR_PLANE: [[f64; 3]; 3] = [[0.; 3], [1., 0., 1e-6], [2., 0., -1.]];
const POLYGON: [[f64; 3]; 5] = [[0.; 3], [4., 0., 0.], [5., 2., 1.], [2., 4., -1.], [-1., 2., 0.]];

pub(super) fn run() {
    let start = [0., 3., 0.];
    let end = [0., 0., -4.];
    for (name, points, degree, s, e) in [
        ("editpoints-linear", &PROFILE[..], 1, None, None),
        ("editpoints-cubic", &PROFILE[..], 3, None, None),
        ("editpoints-start", &PROFILE[..], 3, Some(start), None),
        ("editpoints-end", &PROFILE[..], 2, None, Some(end)),
        ("editpoints-both", &PROFILE[..], 3, Some(start), Some(end)),
        ("editpoints-two", &PROFILE[..2], 3, Some(start), Some(end)),
    ] {
        let (curve, bound) = curve_fit::ep_curve_with_ends(points, degree, s, e).unwrap();
        super::row(name, fit_values(curve, bound, points));
    }
    for (name, points, degree, s, e) in [
        ("editplanes-both", &PROFILE[..], 3, EndCondition::SquareTo([0., -2., 0.]), EndCondition::SquareTo([0., 0., 4.])),
        ("editplanes-free", &PROFILE[..], 1, EndCondition::SquareTo([1., 0., 0.]), EndCondition::SquareTo([-7., 0., 0.])),
        ("editplanes-skip", &NEAR_PLANE[..], 2, EndCondition::SquareTo([0., 0., 1.]), EndCondition::Free),
    ] {
        let fit = curve_fit::ep_curve_with_end_conditions(points, degree, s, e).unwrap();
        let data = fit_values(fit.curve, fit.bound, points);
        super::row(name, condition_values(fit.start).into_iter().chain(condition_values(fit.end)).chain(data));
    }
    for (name, degree) in [("closed-linear", 1), ("closed-cubic", 3)] {
        let curve = curve_fit::closed_cv_curve(&POLYGON, degree).unwrap();
        super::row(name, curve_values(curve));
    }
    let duplicate = [PROFILE[0], PROFILE[0], PROFILE[1]];
    let near_zero = [[0.; 3], [1e-14, 0., 0.], [2e-14, 0., 0.]];
    super::row("editpoints-invalid", [
        curve_fit::ep_curve(&duplicate, 2).is_err(),
        curve_fit::ep_curve(&PROFILE, PROFILE.len()).is_err(),
        curve_fit::ep_curve_with_ends(&PROFILE, 1, Some(start), None).is_err(),
        curve_fit::ep_curve_with_ends(&PROFILE, 3, Some([0.; 3]), None).is_err(),
        curve_fit::ep_curve_with_end_conditions(&PROFILE, 3, EndCondition::SquareTo([0.; 3]), EndCondition::Free).is_err(),
        curve_fit::ep_curve(&near_zero, 2).is_err(),
        curve_fit::closed_cv_curve(&POLYGON[..2], 1).is_err(),
        curve_fit::closed_cv_curve(&POLYGON, 5).is_err(),
    ].map(|failed| if failed { 1. } else { 0. }));
}

fn fit_values(curve: Curve, bound: f64, points: &[[f64; 3]]) -> Vec<f64> {
    let data: Vec<_> = points.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect();
    let parameters = param_values(&data, ParamMethod::ChordLength).unwrap();
    [bound, parameters.len() as f64].into_iter().chain(parameters).chain(curve_values(curve)).collect()
}

fn curve_values(curve: Curve) -> Vec<f64> {
    let Curve::Spline { knots, points } = curve else { panic!("expected a polynomial spline") };
    [knots.len() as f64, points.len() as f64].into_iter().chain(knots).chain(points.into_iter().flatten()).collect()
}

fn condition_values(condition: EndCondition) -> [f64; 4] {
    match condition {
        EndCondition::Free => [0.; 4],
        EndCondition::SquareTo([x, y, z]) => [1., x, y, z],
    }
}
