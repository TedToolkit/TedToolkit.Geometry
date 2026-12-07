use solidcore::{
    Kernel, Vec3,
    curve::{curve::Curve, line::Line},
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};

pub(super) fn run() {
    let k = Kernel::default();
    let quadratic = [[0., 0.], [2., 0.], [2., 2.]];
    let mirrored = quadratic.map(|[x, y]| [x, -y]);
    let square = [[0., 0.], [1., 0.], [1., 1.], [0., 1.], [0., 0.],
        [1., 0.], [1., 1.], [0., 1.], [0., 0.]];
    for (name, points, knots, degree, range, samples) in [
        ("left", quadratic.as_slice(), [0., 0., 0., 1., 1., 1.].as_slice(), 2, [0., 1.], 5),
        ("right", mirrored.as_slice(), &[0., 0., 0., 1., 1., 1.], 2, [0., 1.], 5),
        ("trimmed", quadratic.as_slice(), &[0., 0., 0., 1., 1., 1.], 2, [0.25, 0.75], 7),
        ("winding", square.as_slice(), &[0., 0., 1., 2., 3., 4., 5., 6., 7., 8., 8.], 1, [0., 8.], 8),
        ("knot-end", [[0., 0.], [1., 0.], [1., 1.]].as_slice(), &[0., 0., 0.5, 1., 1.], 1, [0., 0.5], 5),
        ("stationary", [[0., 0.], [0., 0.], [1., 2.], [2., 2.]].as_slice(),
            &[0., 0., 0., 0., 1., 1., 1., 1.], 3, [0., 1.], 5),
    ] {
        let controls = points.iter().map(|&[x, y]| CPoint::new(x, y, 0., NOW)).collect();
        let spline = Nurb::new(controls, degree, knots.to_vec()).unwrap();
        let curve = Curve::from(BSplineCurve::from_nurb(spline, 2, false));
        let range = Extent1d::from_min_max(range[0], range[1]);
        emit(name, &k, &curve, range, samples);
    }
    let line = Curve::from(Line::create_line_segment(2, Vec3::ZERO, Vec3::new(2., 1., 0.), None).unwrap());
    emit("line", &k, &line, line.natural_interval(), 5);
    certified_lengths(&k);
}

fn emit(name: &str, k: &Kernel, curve: &Curve, range: Extent1d, samples: usize) {
    let (length, turn) = curve.approximate_length(k, &range, samples, true).unwrap();
    super::row(&format!("planar-length-{name}"), [length, turn.unwrap().to_radians()]);
}

fn certified_lengths(k: &Kernel) {
    let line = Curve::from(Line::create_line_segment(3, Vec3::ZERO, Vec3::new(2., 1., 2.), None).unwrap());
    let cubic = Nurb::new(vec![
        CPoint::new(0., 0., 0., NOW), CPoint::new(0., 1.4, 0.2, NOW),
        CPoint::new(2., -0.5, 0.6, NOW), CPoint::new(3., 1., 2., NOW),
    ], 3, vec![0., 0., 0., 0., 1., 1., 1., 1.]).unwrap();
    let cubic = Curve::from(BSplineCurve::from_nurb(cubic, 3, false));
    let rational = Curve::from(solidcore::primitive::api_curves::create_arc(Vec3::ZERO, 1., 0., 90.).unwrap());
    for (name, curve, interval, width) in [
        ("line", &line, line.natural_interval(), 1e-9),
        ("cubic", &cubic, Extent1d::from_min_max(0.125, 0.875), 1e-5),
        ("rational", &rational, rational.natural_interval(), 1e-5),
        ("floor", &line, line.natural_interval(), 0.),
    ] {
        let result = curve.length_bound(k, &interval, width);
        let values = result.map_or([0., 0., 0.], |bound| [1., bound.lower, bound.upper]);
        super::row(&format!("certified-length-{name}"), values);
    }
}
