use solidcore::{
    Kernel, curve::from_parameters::from_parameters,
    geom::{extent1d::Extent1d, tol::USE_DEFAULT, vector2d::Vec2},
    query::continuity::{CurvatureAt, curvature_of, curve_comb, curve_curvature, edge_comb, iso_comb, iso_curvature},
    surface::from_parameters::from_parameters as surface_from_parameters,
    topology::{
        brep::{p2::ArenaNotifyState, p3::new_brep, p5::create_wire_edge_from_curve,
            p8::{create_face_from_surface, FaceBuildEnv}},
        brep_cache::{CacheObject, arena_identity}, face::p1::turn_over, topology_traverser::Marks,
    },
};
use solidcore_record::brep::{Curve, Surface};
use solidcore_record::brep::Frame;
use solidcore_ops::{Body, Order, continuity::CombTooth, curve::curve_comb as record_comb};
use std::f64::consts::FRAC_1_SQRT_2;

const REPEATED: [f64; 8] = [0., 0., 0., 0.5, 0.5, 1., 1., 1.];
const QUARTER: [[f64; 2]; 3] = [[3., 0.], [3., 3.], [0., 3.]];
const WEIGHTS: [f64; 3] = [1., FRAC_1_SQRT_2, 1.];

pub(super) fn run() {
    let mut k = Kernel::default();
    curve_samples(&k);
    edge_samples(&mut k);
    surface_samples(&mut k);
    record_curves();
}

fn curve_samples(k: &Kernel) {
    let arc = Curve::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.], homogeneous: QUARTER.into_iter()
        .zip(WEIGHTS).map(|([x, y], w)| [x * w, y * w, 0., w]).collect() };
    let cusp = Curve::Spline { knots: [vec![0.; 4], vec![1.; 4]].concat(),
        points: vec![[-1., 0., 0.], [1., 0., 0.], [-1., 0., 0.], [1., 0., 0.]] };
    let crease = Curve::Spline { knots: REPEATED.to_vec(),
        points: vec![[0., 0., 0.], [1., 1., 0.], [2., 0., 0.], [3., 0., 0.], [4., 0., 0.]] };
    let unit = Extent1d::from_min_max(0., 1.);
    for (name, curve, samples) in [("curvature-arc", arc, 6), ("curvature-cusp", cusp, 5), ("curvature-crease", crease, 3)] {
        let definition = solidcore_convert::curve(&curve).unwrap();
        let curve = from_parameters(k, &definition, [0., 1.]).unwrap().curve;
        emit(name, curve_comb(k, &curve, unit, samples, false).unwrap());
        emit(&format!("{name}-middle"), curvature_of(k, &curve, 0.5).unwrap());
        if name == "curvature-arc" {
            emit("curvature-empty", curve_comb(k, &curve, unit, 0, false).unwrap());
            emit("curvature-one", curve_comb(k, &curve, unit, 1, false).unwrap());
            super::row("curvature-invalid", [u8::from(curvature_of(k, &curve, f64::NAN).is_err()) as f64]);
        }
    }
}

fn edge_samples(k: &mut Kernel) {
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let closed = Curve::Spline { knots: [vec![2.; 4], vec![8.; 4]].concat(),
        points: vec![[0., 0., 0.], [3., 4., 0.], [4., -1., 1.], [0., 0., 0.]] };
    let closed = solidcore_convert::curve(&closed).unwrap();
    let mut order = Order { faces: vec![], edges: vec![], vertices: vec![] };
    for (name, span) in [("curvature-edge-open", [3., 6.]), ("curvature-edge-closed", [2., 8.])] {
        let spec = from_parameters(k, &closed, span).unwrap();
        let edge = create_wire_edge_from_curve(k, &mut body, spec.curve, spec.interval).unwrap();
        order.edges.push(edge);
        emit(name, edge_comb(k, &body, edge, 5).unwrap());
        emit(&format!("{name}-middle"), curve_curvature(k, &body, edge, 4.).unwrap());
    }
    let circle = Curve::Circle { frame: frame(), radius: 3. };
    let span = [0.27, 2.21];
    let curve = solidcore_convert::curve(&circle).unwrap();
    let spec = from_parameters(k, &curve, span).unwrap();
    order.edges.push(create_wire_edge_from_curve(k, &mut body, spec.curve, spec.interval).unwrap());
    let body = Body::from_kernel(body);
    for (index, name) in ["ops-curvature-edge-open", "ops-curvature-edge-closed", "ops-curvature-edge-circle"].into_iter().enumerate() {
        emit_record(name, body.edge_comb(&order, index, 5).unwrap());
    }
    super::row("ops-curvature-edge-invalid", [
        body.edge_comb(&order, 3, 5).is_err(), body.edge_comb(&order, 0, 1).is_err(), body.edge_comb(&order, 0, 2001).is_err(),
    ].map(flag));
}

fn surface_samples(k: &mut Kernel) {
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let cylinder = Surface::RationalSpline {
        u_knots: vec![0., 0., 0., 1., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        homogeneous: QUARTER.into_iter().zip(WEIGHTS)
            .map(|([x, y], w)| vec![[x*w, y*w, 0., w], [x*w, y*w, 4.*w, w]]).collect(),
    };
    let pole = Surface::Spline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        points: vec![vec![[0.; 3], [0., 1., 0.]], vec![[0.; 3], [2., 1., 1.]]],
    };
    let crease = Surface::Spline {
        u_knots: REPEATED.to_vec(), v_knots: vec![0., 0., 1., 1.],
        points: [[0., 0.], [1., 1.], [2., 0.], [3., 0.], [4., 0.]].into_iter()
            .map(|[x, y]| vec![[x, y, 0.], [x, y, 1.]]).collect(),
    };
    let mut order = Order { faces: vec![], edges: vec![], vertices: vec![] };
    for (name, surface) in [("iso-cylinder", cylinder), ("iso-pole", pole), ("iso-crease", crease)] {
        let definition = solidcore_convert::surface(&surface).unwrap();
        let (surface, domain) = surface_from_parameters(k, &definition, [[0., 1.], [0., 1.]]).unwrap();
        let face = {
            let mut state = ArenaNotifyState::new(&body);
            let mut env = state.env(None);
            let mut marks = Marks::default();
            let mut fenv = FaceBuildEnv { env: &mut env, marks: &mut marks,
                this_face: &|f| arena_identity(CacheObject::Face(f)) };
            create_face_from_surface(k, &mut body, Some(surface), &domain, &mut fenv).unwrap()
        };
        order.faces.push(face);
        let along_u = name != "iso-pole";
        emit(name, iso_comb(k, &body, face, along_u, 0.5, [0., 1.], 5).unwrap());
        emit(&format!("{name}-middle"), iso_curvature(k, &body, face, Vec2::new(0.5, 0.5), along_u).unwrap());
        if name == "iso-cylinder" {
            emit("iso-cylinder-reverse-v", iso_comb(k, &body, face, false, 0.25, [0.8, 0.2], 4).unwrap());
            super::row("iso-invalid", [u8::from(iso_comb(k, &body, face, true, f64::INFINITY, [0., 1.], 0).is_err()) as f64]);
        }
    }
    let face = order.faces[0];
    turn_over(k, &mut body, face).unwrap();
    emit("iso-cylinder-opposite", iso_curvature(k, &body, face, Vec2::new(0.6, 0.25), false).unwrap());
    turn_over(k, &mut body, face).unwrap();

    let ops = Body::from_kernel(body);
    for (index, name, along_u) in [(0, "ops-iso-cylinder", true), (1, "ops-iso-pole", false), (2, "ops-iso-crease", true)] {
        emit_record(name, ops.iso_comb(&order, index, along_u, 0.5, [0., 1.], 5).unwrap());
    }
    emit_record("ops-iso-cylinder-reverse-v", ops.iso_comb(&order, 0, false, 0.25, [0.8, 0.2], 4).unwrap());
    super::row("ops-iso-invalid", [
        ops.iso_comb(&order, 3, true, 0.5, [0., 1.], 5).is_err(),
        ops.iso_comb(&order, 0, true, f64::INFINITY, [0., 1.], 5).is_err(),
        ops.iso_comb(&order, 0, true, 0.5, [0., f64::NAN], 5).is_err(),
        ops.iso_comb(&order, 0, true, 0.5, [0., 1.], 1).is_err(),
        ops.iso_comb(&order, 0, true, 0.5, [0., 1.], 2001).is_err(),
    ].map(flag));
}

fn frame() -> Frame {
    Frame { origin: [1., -2., 0.5], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }
}

fn record_curves() {
    let circle = Curve::Circle { frame: frame(), radius: 3. };
    let ellipse = Curve::Ellipse { frame: frame(), radii: [4., 2.] };
    let line = Curve::Line { start: [1., 0., 2.], end: [4., 2., 5.] };
    let straight = Curve::Spline { knots: vec![0., 0., 0., 1., 1., 1.],
        points: vec![[0.; 3], [5., 5., 0.], [10., 10., 0.]] };
    let polyline = Curve::Polyline { points: vec![[0.; 3], [1., 0., 0.], [1., 0., 0.], [2., 2., 0.]] };
    let weighted = Curve::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.], homogeneous: QUARTER.into_iter()
        .zip(WEIGHTS).map(|([x, y], w)| [x * w, y * w, 0., w]).collect() };
    for (name, curve, span, count) in [
        ("ops-curvature-circle", &circle, [0.27, 2.21], 8),
        ("ops-curvature-ellipse", &ellipse, [5.7, 8.1], 9),
        ("ops-curvature-full", &ellipse, [0.5, 0.5 + std::f64::consts::TAU], 9),
        ("ops-curvature-two-turn-bounds", &circle, [0., 2. * std::f64::consts::TAU], 7),
        ("ops-curvature-short-bounds", &circle, [0.25, 0.2500000001], 5),
        ("ops-curvature-line", &line, [-1.25, 1.6], 6),
        ("ops-curvature-single-parameter", &line, [0.25, 0.25], 2),
        ("ops-curvature-straight", &straight, [0., 1.], 5),
        ("ops-curvature-polyline", &polyline, [0., 3.], 7),
        ("ops-curvature-weighted", &weighted, [0.07, 0.86], 7),
    ] {
        emit_record(name, record_comb(curve, span, count).unwrap());
    }
    let max = record_comb(&line, [0., 1.], 2000).unwrap();
    super::row("ops-curvature-max", [max.len() as f64, max.first().unwrap().at[0], max.last().unwrap().at[0]]);
    let signed = Curve::RationalSpline { knots: vec![0., 0., 1., 1.], homogeneous: vec![[0., 0., 0., 1.], [1., 0., 0., -1.]] };
    let zero = Curve::Circle { frame: frame(), radius: 0. };
    let invalid_frame = Frame { x_axis: [2., 0., 0.], ..frame() };
    let skew = Curve::Circle { frame: invalid_frame, radius: 3. };
    super::row("ops-curvature-invalid", [
        record_comb(&line, [0., 1.], 1).is_err(), record_comb(&line, [0., 1.], 2001).is_err(),
        record_comb(&line, [0., f64::NAN], 5).is_err(), record_comb(&line, [1., 0.], 5).is_err(),
        record_comb(&signed, [0., 0.25], 5).is_err(), record_comb(&zero, [0., 1.], 5).is_err(),
        record_comb(&skew, [0., 1.], 5).is_err(),
    ].map(flag));
    super::row("ops-curvature-conic-limits", [
        record_comb(&circle, [0.25, 0.25], 5).is_err(),
        record_comb(&circle, [0.25, 0.2500000001], 5).is_err(),
        record_comb(&circle, [0.25, 0.25 + std::f64::consts::TAU - 1e-5], 5).is_err(),
        record_comb(&circle, [0., 2. * std::f64::consts::TAU], 5).is_err(),
    ].map(flag));
}

fn flag(value: bool) -> f64 { f64::from(u8::from(value)) }

fn emit_record(name: &str, stations: Vec<CombTooth>) {
    super::row(name, [stations.len() as f64].into_iter().chain(stations.into_iter()
        .flat_map(|s| s.at.into_iter().chain(s.curvature))));
}

fn emit(name: &str, values: impl IntoIterator<Item = CurvatureAt>) {
    let stations: Vec<_> = values.into_iter().collect();
    super::row(name, [stations.len() as f64].into_iter().chain(stations.into_iter()
        .flat_map(|s| [s.point.x, s.point.y, s.point.z, s.curvature.x, s.curvature.y, s.curvature.z])));
}
