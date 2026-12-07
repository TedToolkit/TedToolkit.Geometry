use solidcore::{
    curve::iso_curve::IsoCurve,
    kernel::Kernel,
    nurbs::b_spline_surface::p1::SurfParamType,
    surface::from_parameters::from_parameters,
    Vec3,
};
use solidcore_record::brep::Surface;
use std::f64::consts::FRAC_1_SQRT_2;

pub(super) fn run() {
    let k = Kernel::default();
    let patch = Surface::Spline {
        u_knots: vec![0., 0., 2., 2.],
        v_knots: vec![-1., -1., 3., 3.],
        points: vec![vec![[0., 0., 0.], [0., 1., 0.]], vec![[1., 0., 1.], [1., 1., 2.]]],
    };
    let quarter = Surface::RationalSpline {
        u_knots: vec![2., 2., 2., 8., 8., 8.],
        v_knots: vec![-3., -3., 5., 5.],
        homogeneous: [[2., 0., 1.], [2., 2., FRAC_1_SQRT_2], [0., 2., 1.]].into_iter()
            .map(|[x, y, w]| vec![[x*w, y*w, 0., w], [x*w, y*w, 4.*w, w]]).collect(),
    };
    let crease = Surface::Spline {
        u_knots: vec![0., 0., 0.4, 1., 1.],
        v_knots: vec![-1., -1., 3., 3.],
        points: [[0., 0.], [1., 0.], [1., 2.]].into_iter()
            .map(|[x, y]| vec![[x, y, 0.], [x, y, 1.]]).collect(),
    };
    let (patch, _) = from_parameters(&k, &solidcore_convert::surface(&patch).unwrap(), [[0., 2.], [-1., 3.]]).unwrap();
    let (quarter, _) = from_parameters(&k, &solidcore_convert::surface(&quarter).unwrap(), [[2., 8.], [-3., 5.]]).unwrap();
    let (crease, _) = from_parameters(&k, &solidcore_convert::surface(&crease).unwrap(), [[0., 1.], [-1., 3.]]).unwrap();
    for (name, surface, axis, fixed, t, left) in [
        ("fixed-u", &patch, SurfParamType::U, 1., 0.5, false),
        ("fixed-v", &patch, SurfParamType::V, 1., 0.5, false),
        ("clamped-u", &patch, SurfParamType::U, 6., 0.5, false),
        ("clamped-v", &patch, SurfParamType::V, -8., 0.5, false),
        ("rational", &quarter, SurfParamType::V, 1., 4.2, false),
        // SolidCore's Side names describe half-open spans. Label the limiting
        // derivatives by the direction of approach used by the managed API.
        ("crease-left", &crease, SurfParamType::V, 1., 0.4, false),
        ("crease-right", &crease, SurfParamType::V, 1., 0.4, true),
    ] {
        let iso = IsoCurve::from_surface(&k, surface.copy(&k).unwrap(), axis, fixed, true, true).unwrap();
        let interval = iso.natural_interval();
        let uv_line = iso.create_uv_iso_line_with_nurb(&k).unwrap();
        let uv = uv_line.evaluate_point(&k, t).unwrap();
        let point = iso.evaluate_point(&k, t).unwrap();
        let jet = iso.evaluate(&k, t, 3, left, false).unwrap();
        let (knots, multiplicities) = iso.knots(None).unwrap();
        let mut row = vec![iso.iso_parameter(), interval.min(), interval.max(), t, knots.len() as f64];
        for p in [uv, point].into_iter().chain(jet) {
            push(&mut row, p);
        }
        for (knot, multiplicity) in knots.into_iter().zip(multiplicities) {
            row.extend([knot, multiplicity as f64]);
        }
        super::row(&format!("implicit-iso-{name}"), row);
    }
}

fn push(row: &mut Vec<f64>, p: Vec3) {
    row.extend([p.x, p.y, p.z]);
}
