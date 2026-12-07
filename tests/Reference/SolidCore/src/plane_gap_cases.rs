use solidcore::{
    Kernel, Point3, Vec3,
    curve::curve::Curve,
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::{CPoint, NOW}},
    query::face::p1::faces_on_other_surfaces,
};

pub(super) fn capture(k: &mut Kernel) {
    let band = 2e-5;
    for (name, ratio) in [("asymmetric-over", 1.005), ("asymmetric-within", 0.99)] {
        let u = Vec3::X;
        let v = Vec3::Y;
        let origin = Point3::ZERO;
        let h = 10.;
        let points = [CPoint::new(0., 0., 0., NOW), CPoint::new(2. / 3., 0., 0., NOW),
            CPoint::new(4. / 3., 2.25 * h, 0., NOW), CPoint::new(2., 0., 0., NOW)];
        let raw = crv_basic::Curve::new(points.to_vec(), 3, vec![0., 0., 0., 0., 1., 1., 1., 1.]).unwrap();
        observe(k, name, origin, u, v, 2., ratio * band / h,
            Curve::from(BSplineCurve::from_nurb(raw, 3, false)), 1.);
    }
    let r = 50.;
    let w = std::f64::consts::FRAC_1_SQRT_2;
    for (name, ratio, end) in [("rational-over", 1.005, 1.), ("rational-within", 0.99, 1.), ("rational-trimmed", 1.005, 0.25)] {
        let raw = crv_basic::Curve::new(vec![CPoint::new(r, 0., 0., 1.), CPoint::new(r * w, r * w, 0., w),
            CPoint::new(0., r, 0., 1.)], 2, vec![0., 0., 0., 1., 1., 1.]).unwrap();
        observe(k, name, Point3::new(r, 0., 0.), Vec3::new(-w, w, 0.), Vec3::new(-w, -w, 0.),
            r / w, ratio * band / (r * (1. - w)), Curve::from(BSplineCurve::from_nurb(raw, 3, false)), end);
    }
}

#[allow(clippy::too_many_arguments)]
fn observe(k: &mut Kernel, name: &str, origin: Point3, u: Vec3, v: Vec3, width: f64, sine: f64, curve: Curve, end: f64) {
    let (mut body, face) = super::sheet_in_chart(k, origin, u, v, width, 0.1);
    let joint = super::pick(k, &body, origin + 0.5 * width * u);
    let edge = body.edge_mut(joint).unwrap();
    edge.curve = Some(curve);
    edge.interval = Extent1d::from_min_max(0., end);
    let other_v = (1. - sine * sine).sqrt() * v + sine * Vec3::Z;
    let (other, other_face) = super::sheet_in_chart(k, origin, u, other_v, width, 0.1);
    let answer = faces_on_other_surfaces(k, &body, face, &other, other_face).unwrap();
    crate::row(&format!("plane-gap-{name}"), [u8::from(answer) as f64]);
}
