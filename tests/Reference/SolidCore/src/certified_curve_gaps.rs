use solidcore::{
    Kernel, Point3,
    curve::curve::Curve,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic,
        math::{CPoint, NOW}, srf_basic},
    primitive::api_primitives::create_box,
    query::curve_surface_gap::{curve_face_gap_bound_within, curve_uv_gap_bound, curve_uv_gap_lower_bound, trim_image_gap_bound},
    surface::surface::Surface,
};
use solidcore_ops::curve_gap::{GapCurve, curve_face_gap_bound};
use solidcore_record::brep::{Curve as RecordCurve, Frame};

pub(super) fn run() {
    let k = Kernel::default();
    let plane = ribbon(&[(0., 0., 0., NOW), (1., 0., 0., NOW)], 1, vec![0., 0., 1., 1.], false);
    let line = spline(&[[0.2, 0.3, 4.2e-7], [0.7, 0.6, 4.2e-7]], 1, vec![0., 0., 1., 1.], 3);
    let guide = spline(&[[0.2, 0.3, 0.], [0.7, 0.6, 0.]], 1, vec![0., 0., 1., 1.], 2);
    let reversed = spline(&[[0.7, 0.6, 0.], [0.2, 0.3, 0.]], 1, vec![0., 0., 1., 1.], 2);
    let at = |t: f64, height| [0.2 + 0.5 * t, 0.3 + 0.3 * t, height];
    let spike = spline(&[at(0., 0.), at(1./64., 1e-3), at(1./32., 0.), at(1., 0.)], 1,
        vec![0., 0., 1./64., 1./32., 1., 1.], 3);
    capture("line", &k, &line, &guide, &plane, [0., 1.], 0.31, 1e-9);
    capture("reversed", &k, &line, &reversed, &plane, [0., 1.], 0.31, 1e-9);
    capture("spike", &k, &spike, &guide, &plane, [0., 1.], 1./64., 1e-9);
    capture("empty", &k, &line, &guide, &plane, [0.5, 0.5], 0.5, 1e-9);

    let curve_knots = vec![0., 0., 0., 1., 1., 1.];
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let controls = [(1., 0., 0., 1.), (1., 1., 0., w), (0., 1., 0., 1.)];
    let round = ribbon(&controls, 2, curve_knots.clone(), true);
    let raised = controls.map(|(x, y, _, w)| CPoint::new(x*w, y*w, 0.52*w, w));
    let raised = BSplineCurve::from_nurb(crv_basic::Curve::new(raised.to_vec(), 2, curve_knots).unwrap(), 3, false);
    let uv = spline(&[[0., 0.5, 0.], [1., 0.5, 0.]], 1, vec![0., 0., 1., 1.], 2);
    capture("rational", &k, &raised, &uv, &round, [0., 1.], 0.65, 1e-7);

    let fold = ribbon(&[(0., 0., 0.1, NOW), (0.5, 0., 0., NOW), (1., 0., 0.1, NOW)], 1,
        vec![0., 0., 0.5, 1., 1.], false);
    let above = spline(&[[0., 0.5, 0.08], [1., 0.5, 0.08]], 1, vec![0., 0., 1., 1.], 3);
    capture("crease", &k, &above, &uv, &fold, [0., 1.], 0.5, 1e-7);

    homogeneous_cases(&k, &plane);
    trim_image_cases(&k, &plane);
    face_cases();
}

fn trim_image_cases(k: &Kernel, plane: &Surface) {
    let emit = |name: &str, c: &BSplineCurve, uv: &BSplineCurve, range| {
        let paired = curve_uv_gap_bound(k, c, uv, plane, range, 1e-9).unwrap();
        let image = trim_image_gap_bound(k, plane, &Curve::from(c.clone_exact()), &Curve::from(uv.clone_exact()), range, 1e-9).unwrap();
        super::row(&format!("trim-image-gap-{name}"), encode(paired).into_iter().chain(encode(image)));
    };
    let a = [0.2, 0.3, 0.];
    let b = [0.7, 0.6, 0.];
    let linear = |a, b, dim| spline(&[a, b], 1, vec![0., 0., 1., 1.], dim);
    let lifted = |p: [f64; 3], z| [p[0], p[1], z];
    let uv = linear(a, b, 2);
    let curve = spline(&[lifted(a, 3e-4), [0.55, 0.51, 3e-4], lifted(b, 3e-4)],
        2, vec![0., 0., 0., 1., 1., 1.], 3);
    emit("speed", &curve, &uv, [0., 1.]);
    emit("empty", &curve, &uv, [0.5, 0.5]);

    let spatial = linear(a, b, 3);
    let bow = spline(&[a, [0.42, 0.5, 0.], b], 2, vec![0., 0., 0., 1., 1., 1.], 2);
    emit("bow", &spatial, &bow, [0., 1.]);

    let spatial = linear(lifted(a, 1e-4), lifted(b, 1e-4), 3);
    let backward = spline(&[a, [a[0] - 5e-10, a[1] - 3e-10, 0.], b], 1,
        vec![0., 0., 5e-7, 1., 1.], 2);
    emit("backtrack", &spatial, &backward, [0., 1.]);
    let short = 1e-5 / (0.5_f64.powi(2) + 0.3_f64.powi(2)).sqrt();
    let short_uv = linear(a, [b[0] - short * 0.5, b[1] - short * 0.3, 0.], 2);
    emit("short", &spatial, &short_uv, [0., 1.]);

    let jump = spline(&[[0.2, 0.30018, 0.], [0.200001, 0.3, 0.], [0.7, 0.3, 0.]],
        1, vec![0., 0., 0.001, 1., 1.], 3);
    let over = linear([0.2, 0.3002, 0.], [0.7, 0.3002, 0.], 2);
    emit("drop-jump", &jump, &over, [0., 1.]);
}

fn homogeneous_cases(k: &Kernel, plane: &Surface) {
    let knots = [0., 0., 0., 1., 1., 1.];
    let positive = [[2.5, 3., 1.25, 10.], [1.5, 1.5, 0.375, 3.], [6., 4., 1., 8.]];
    let negative = positive.map(|p| p.map(|x| -x));
    let mixed = [[0.25, 0.3, 0.125, 1.], [-0.125, -0.125, -0.03125, -0.25], [0.75, 0.6, 0.125, 1.]];
    let zero = [[0.25, 0.3, 0.125, 1.], [0.1, 0.05, 0., 0.], [0.75, 0.6, 0.125, 1.]];
    for (name, controls) in [("stored", positive), ("negative", negative), ("mixed", mixed), ("zero", zero)] {
        let points = homogeneous(&controls, 2, &knots, 3);
        let guide = homogeneous(&controls.map(|[x,y,_,w]| [x,y,0.,w]), 2, &knots, 3);
        capture(&format!("homogeneous-{name}"), k, &points, &guide, plane, [0.,1.], 0.37, 1e-7);
    }

    let pole = homogeneous(&[[0.25, 0.5, 0.125, 1.], [-0.75, -0.5, -0.125, -1.]], 1, &[0.,0.,1.,1.], 3);
    let guide = spline(&[[0.25, 0.5, 0.], [0.75, 0.5, 0.]], 1, vec![0.,0.,1.,1.], 3);
    capture("homogeneous-pole", k, &pole, &guide, plane, [0.,1.], 0.5, 1e-7);

    let jump = spline(&[[0.25,0.5,0.02], [0.435,0.5,0.4], [0.435,0.5,0.01], [0.75,0.5,0.01]],
        1, vec![0.,0.,0.37,0.37,1.,1.], 3);
    capture("homogeneous-break", k, &jump, &guide, plane, [0.,1.], 0.37, 1e-7);
}

fn homogeneous(controls: &[[f64;4]], degree: usize, knots: &[f64], dim: u64) -> BSplineCurve {
    let stored = controls.iter().map(|p| CPoint::new(p[0], p[1], p[2], p[3])).collect();
    BSplineCurve::from_nurb(crv_basic::Curve::new(stored, degree, knots.to_vec()).unwrap(), dim, false)
}

fn capture(name: &str, k: &Kernel, curve: &BSplineCurve, uv: &BSplineCurve, target: &Surface,
        range: [f64; 2], t: f64, floor: f64) {
    let upper = curve_uv_gap_bound(k, curve, uv, target, range, floor).unwrap();
    let lower = curve_uv_gap_lower_bound(k, curve, uv, target, t).unwrap();
    super::row(&format!("certified-curve-gap-{name}"), encode(upper).into_iter().chain(encode(lower)));
}

fn face_cases() {
    let mut k = Kernel::default();
    let body = create_box(&mut k, Point3::ZERO, 1., 2., 3.).unwrap();
    let face = body.face_list().iter().copied().find(|&id| {
        let f = body.face(id).unwrap();
        let middle = f.uv_domain.evaluate(0.5, 0.5);
        (f.surface.as_ref().unwrap().evaluate_point(&k, middle).unwrap().z - 3.).abs() < 1e-12
    }).unwrap();
    let height = 3. + 6.8e-5;
    let controls = [[0.2, 0.3, height], [0.9, 0.5, height], [0.3, 1.7, height]];
    let line = [controls[0], controls[2]];
    let record = RecordCurve::Spline { points: line.to_vec(), knots: vec![0., 0., 1., 1.] };
    let gap_curve = GapCurve::new(&record).unwrap();
    let linear = curve_face_gap_bound(&k, &body, face, &gap_curve, [0., 1.], 1e-7).unwrap();
    super::row("certified-curve-gap-face-line", encode(linear));

    let bow = spline(&controls, 2, vec![0., 0., 0., 1., 1., 1.], 3);
    let tight = curve_face_gap_bound_within(&k, &body, face, &bow, [0., 1.], 1e-9, [f64::NEG_INFINITY, f64::INFINITY]).unwrap();
    let enough = curve_face_gap_bound_within(&k, &body, face, &bow, [0., 1.], 1e-9, [6.868e-5, f64::INFINITY]).unwrap();
    let empty = curve_face_gap_bound_within(&k, &body, face, &bow, [0.5, 0.5], 1e-9, [f64::NEG_INFINITY, f64::INFINITY]).unwrap();
    super::row("certified-curve-gap-face-bow", encode(tight).into_iter().chain(encode(enough)).chain(encode(empty)));

    let frame = Frame { origin: [0.5, 1., 3.04], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let ellipse = RecordCurve::Ellipse { frame: frame.clone(), radii: [0.25, 0.3] };
    let circle = RecordCurve::Circle { frame, radius: 0.25 };
    for (name, curve, angles) in [("ellipse", &ellipse, [0.31, 1.7]), ("circle", &circle, [5.95, 6.65])] {
        let (prepared, range) = GapCurve::of_conic(curve, angles).unwrap().unwrap();
        let gap = curve_face_gap_bound(&k, &body, face, &prepared, range, 1e-7).unwrap();
        super::row(&format!("certified-curve-gap-face-{name}"), encode(gap));
    }
}

fn encode(value: Option<f64>) -> [f64; 2] {
    value.map_or([0., 0.], |v| [1., v])
}

fn spline(points: &[[f64; 3]], degree: usize, knots: Vec<f64>, dim: u64) -> BSplineCurve {
    let points = points.iter().map(|p| CPoint::new(p[0], p[1], p[2], NOW)).collect();
    BSplineCurve::from_nurb(crv_basic::Curve::new(points, degree, knots).unwrap(), dim, false)
}

fn ribbon(points: &[(f64, f64, f64, f64)], degree: usize, knots: Vec<f64>, rational: bool) -> Surface {
    let rows = points.iter().map(|&(x, y, z, w)| {
        let point = |v| {
            let offset = if rational { [x, y, z + v] } else { [x, y + v, z] };
            let scale = if rational { w } else { 1. };
            CPoint::new(offset[0]*scale, offset[1]*scale, offset[2]*scale, w)
        };
        vec![point(0.), point(1.)]
    }).collect();
    Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(rows, degree, 1, knots, vec![0., 0., 1., 1.]).unwrap(), false))
}
