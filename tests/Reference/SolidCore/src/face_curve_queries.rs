use solidcore_ops::{curve_knots, face_surface::{Exact, FaceSurface}};
use solidcore_record::brep::{Brep, Curve, Face, Frame, Surface, VERSION};
use std::f64::consts::FRAC_1_SQRT_2;
use solidcore::nurbs::{crv_basic::Curve as KernelCurve, crv_deviation::certified_distance, math::{CPoint, NOW}};
use solidcore_ops::Error;

pub(super) fn run() {
    curve_edits();
    face_evaluations();
}

fn curve_edits() {
    let points = [[0., 0., 0.], [1., 2., 0.], [2., -1., 0.], [3., 3., 0.], [4., 0., 1.], [5., 1., 0.]];
    let knots = vec![2., 2., 2., 2., 4., 6., 8., 8., 8., 8.];
    let plain = Curve::Spline { points: points.to_vec(), knots: knots.clone() };
    let rational = Curve::RationalSpline {
        knots,
        homogeneous: points.into_iter().zip([1., 2., 0.5, 1.5, 3., 1.])
            .map(|([x, y, z], w)| [x * w, y * w, z * w, w]).collect(),
    };
    let periodic = Curve::Spline { points: points.to_vec(), knots: (0..10).map(f64::from).collect() };
    let insert = curve_knots::insert_knot(&plain, 4.).unwrap();
    for (name, curve, parameter) in [("insert-plain", &plain, 3.3), ("insert-existing", &plain, 4.),
        ("insert-rational", &rational, 5.1)] {
        super::row(name, curve_values(curve_knots::insert_knot(curve, parameter).unwrap()));
    }
    let full = curve_knots::insert_knot(&insert, 4.).unwrap();
    for (name, curve, parameter) in [("split-plain", &plain, 4.25), ("split-exact", &plain, 6.),
        ("split-snap", &plain, 4.000005), ("split-unsnapped", &plain, 4.000007), ("split-rational", &rational, 5.1)] {
        let (left, right) = curve_knots::split_at(curve, parameter).unwrap();
        super::row(name, curve_values(left).into_iter().chain(curve_values(right)));
    }
    super::row("edit-invalid", [
        curve_knots::insert_knot(&full, 4.).is_err(),
        curve_knots::insert_knot(&plain, 2.).is_err(),
        curve_knots::split_at(&plain, 2.000001).is_err(),
        curve_knots::split_at(&plain, 8.).is_err(),
        curve_knots::split_at(&periodic, 4.5).is_err(),
    ].map(|failed| if failed { 1. } else { 0. }));
    certified_curve_edits(&plain, &rational, &periodic);
}

fn certified_curve_edits(plain: &Curve, rational: &Curve, periodic: &Curve) {
    let inserted = curve_knots::insert_knot(plain, 3.3).unwrap();
    let raised = curve_knots::set_degree(plain, 5, 0.).unwrap();
    for (name, curve, parameter, tolerance) in [
        ("remove-restored", &inserted, 3.3, 1e-9), ("remove-required", plain, 4., 1e-6),
        ("remove-loose", plain, 4., 10.), ("remove-zero", &inserted, 3.3, 0.),
    ] {
        emit_edit(name, curve_knots::remove_knot(curve, parameter, tolerance).map(|(c, d)| (c, Some(d))));
    }
    emit_edit("degree-raised", Ok(raised.clone()));
    for (name, curve, degree, tolerance) in [
        ("degree-identical", plain, 3, 0.), ("degree-back", &raised.0, 3, 1e-9),
        ("degree-required", plain, 2, 1e-6), ("degree-loose", plain, 2, 10.),
        ("degree-twice", plain, 1, 10.), ("degree-rational", rational, 4, 0.),
    ] {
        emit_edit(name, curve_knots::set_degree(curve, degree, tolerance));
    }
    super::row("certificate-invalid", [
        curve_knots::remove_knot(plain, 3., 1.).is_err(),
        curve_knots::remove_knot(rational, 4., 1.).is_err(),
        curve_knots::set_degree(rational, 2, 1.).is_err(),
        curve_knots::set_degree(periodic, 4, 0.).is_err(),
        curve_knots::set_degree(plain, 17, 0.).is_err(),
        curve_knots::set_degree(plain, 4, f64::NAN).is_err(),
    ].map(|failed| if failed { 1. } else { 0. }));

    let polyline = polynomial(1, &[[0., 0., 0.], [2., 3., 0.], [4., 0., 0.]], &[2., 2., 5., 8., 8.]);
    let line = polynomial(1, &[[0., 0., 0.], [4., 0., 0.]], &[2., 2., 8., 8.]);
    let cubic = polynomial(3, &[[0., 0., 0.], [4. / 3., 0., 0.], [8. / 3., 0., 0.], [4., 0., 0.]], &[2., 2., 2., 2., 8., 8., 8., 8.]);
    let translated_curve = |points: &[[f64; 3]], knots: &[f64]| {
        let shift = 2_f64.powi(44);
        let moved: Vec<_> = points.iter().map(|p| [p[0] + shift, p[1] - shift, p[2] + shift]).collect();
        polynomial(1, &moved, knots)
    };
    let offset_polyline = translated_curve(&[[0., 0., 0.], [2., 3., 0.], [4., 0., 0.]], &[2., 2., 5., 8., 8.]);
    let offset_line = translated_curve(&[[0., 0., 0.], [4., 0., 0.]], &[2., 2., 8., 8.]);
    let thin = 1e-309;
    let small = polynomial(1, &[[0., thin, 0.], [4., thin, 0.]], &[2., 2., 8., 8.]);
    let tiny_base = polynomial(1, &[[0., 0., 0.], [4e-309, 0., 0.]], &[2., 2., 8., 8.]);
    let tiny_offset = polynomial(1, &[[0., thin, 0.], [4e-309, thin, 0.]], &[2., 2., 8., 8.]);
    for (name, first, second) in [("bound-linear", &polyline, &line), ("bound-elevated", &polyline, &cubic),
        ("bound-translated", &offset_polyline, &offset_line), ("bound-thin", &line, &small),
        ("bound-subnormal", &tiny_base, &tiny_offset)] {
        super::row(name, [certified_distance(first, second).unwrap()]);
    }
}

fn polynomial(degree: usize, points: &[[f64; 3]], knots: &[f64]) -> KernelCurve {
    KernelCurve::new(points.iter().map(|&[x, y, z]| CPoint::new(x, y, z, NOW)).collect(), degree, knots.to_vec()).unwrap()
}

fn emit_edit(name: &str, result: solidcore_ops::Result<(Curve, Option<f64>)>) {
    match result {
        Ok((curve, bound)) => super::row(name, [0., bound.unwrap_or(-1.)].into_iter().chain(curve_values(curve))),
        Err(Error::PastTolerance { bound }) => super::row(name, [1., bound]),
        Err(Error::NoEffect) => super::row(name, [2.]),
        Err(error) => panic!("{name}: {error:?}"),
    }
}

fn curve_values(curve: Curve) -> Vec<f64> {
    match curve {
        Curve::Spline { knots, points } => [knots.len() as f64, points.len() as f64, 0.]
            .into_iter().chain(knots).chain(points.into_iter().flatten()).collect(),
        Curve::RationalSpline { knots, homogeneous } => [knots.len() as f64, homogeneous.len() as f64, 1.]
            .into_iter().chain(knots).chain(homogeneous.into_iter().flatten()).collect(),
        _ => panic!("expected a spline"),
    }
}

fn face_evaluations() {
    let knots = vec![0., 0., 1., 1.];
    let plane = Surface::Plane { origin: [10., 1., 2.], u_axis: [0., 2., 0.], v_axis: [0., 0., -3.] };
    let saddle = Surface::Spline {
        u_knots: knots.clone(), v_knots: knots.clone(),
        points: vec![vec![[0., 0., 0.], [0., 3., 0.]], vec![[2., 0., 0.], [2., 3., 4.]]],
    };
    let fold = Surface::Spline {
        u_knots: vec![0., 0., 0.5, 1., 1.], v_knots: knots.clone(),
        points: vec![vec![[0., 0., 0.], [0., 3., 0.]], vec![[1., 0., 0.], [1., 3., 0.]],
            vec![[2., 0., 2.], [2., 3., 2.]]],
    };
    let weights = [1., FRAC_1_SQRT_2, 1.];
    let cylinder = Surface::Cylinder {
        frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }, radius: 3.,
    };
    let form = Surface::RationalSpline {
        u_knots: vec![0., 0., 0., 1., 1., 1.], v_knots: knots,
        homogeneous: [[3., 0.], [3., 3.], [0., 3.]].into_iter().zip(weights)
            .map(|([x, y], w)| vec![[x * w, y * w, 0., w], [x * w, y * w, 4. * w, w]]).collect(),
    };
    let domain = [[0.2, 0.8], [0.15, 0.75]];
    for (name, surface, nurbs, evaluation, target, seed) in [
        ("face-plane", plane.clone(), None, [0.4, 0.5], [13., 1.9, 0.4], [-2., 2.]),
        ("face-plane-corner", plane, None, [0.4, 0.5], [8., 4., -3.], [0.45, 0.45]),
        ("face-saddle", saddle, None, [0.31, 0.62], [0.7, 1.4, 1.2], [0.7, 0.25]),
        ("face-fold", fold, None, [0.5, 0.6], [1.5, 1.5, 1.], [0.64, 0.4]),
        ("face-cylinder", cylinder.clone(), Some(form), [0.33, 0.56], [3.5, 2., 1.6], [0.63, 0.6]),
    ] {
        let record = sample_face(surface, nurbs, domain);
        let face = FaceSurface::of(&record, 0).unwrap();
        let normal = face.normal(evaluation).unwrap();
        let point = face.point(evaluation).unwrap();
        let closest = face.closest_point(target, seed).unwrap();
        let labeled = if matches!(face.exact(), Exact::Label(_)) { 1. } else { 0. };
        super::row(name, [labeled].into_iter().chain(face.domain().into_iter().flatten()).chain(point).chain(normal)
            .chain(closest.uv).chain(closest.point).chain([closest.distance]));
    }
    let bare = sample_face(cylinder, None, domain);
    super::row("face-invalid", [FaceSurface::of(&bare, 0).is_err(), FaceSurface::of(&bare, 1).is_err()]
        .map(|failed| if failed { 1. } else { 0. }));
}

fn sample_face(surface: Surface, nurbs: Option<Surface>, domain: [[f64; 2]; 2]) -> Brep {
    Brep { version: VERSION, tolerance: 2e-5, regions: vec![], shells: vec![], edges: vec![], vertices: vec![],
        faces: vec![Face { surface, nurbs, domain, loops: vec![] }] }
}
