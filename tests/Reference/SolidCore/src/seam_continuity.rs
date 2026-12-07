use solidcore::{
    Kernel, Vec3,
    curve::{curve::Curve, from_parameters::from_parameters, line::Line},
    eval::{Partials, SurfaceEval, normal_section::{SectionJet, normal_section}},
    geom::{extent1d::Extent1d, tol::USE_DEFAULT},
    query::continuity::{ContinuityAt, continuity_at, continuity_along, continuity_on, continuity_on_surfaces, continuity_over_surfaces},
    surface::{from_parameters::from_parameters as surface_from_parameters, surface::Surface},
    topology::{brep::{p3::new_brep, p5::create_wire_edge_from_curve, sheet::face_on}, face::p2::upward_faceuse},
};
use solidcore_record::brep::{Curve as CurveRecord, Frame, Surface as SurfaceRecord};

pub(super) fn run() {
    sections();
    seams(&mut Kernel::default());
}

fn graph(height: [f64; 5]) -> SurfaceRecord {
    SurfaceRecord::Spline {
        u_knots: [vec![0.; 5], vec![1.; 5]].concat(), v_knots: vec![0., 0., 1., 1.],
        points: height.into_iter().enumerate().map(|(i, z)| {
            let x = i as f64 / 4.;
            vec![[x, 0., z], [x, 1., z]]
        }).collect(),
    }
}

fn sections() {
    let frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let sphere = SurfaceRecord::Sphere { frame: frame.clone(), radius: 4. };
    let cylinder = SurfaceRecord::Cylinder { frame, radius: 5. };
    let shape = graph([0., 0., 0., 1. / 24., 0.25]);
    let saddle = SurfaceRecord::Spline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        points: vec![vec![[-1., -1., 1.], [-1., 1., -1.]], vec![[1., -1., -1.], [1., 1., 1.]]],
    };
    for (name, s, uv, mix) in [
        ("section-sphere-u", &sphere, [0.7, 0.3], [1., 0.]),
        ("section-sphere-v", &sphere, [0.7, 0.3], [0., 1.]),
        ("section-sphere-oblique", &sphere, [0.7, 0.3], [1., 0.5]),
        ("section-cylinder-u", &cylinder, [1.1, 2.], [1., 0.]),
        ("section-cylinder-v", &cylinder, [1.1, 2.], [0., 1.]),
        ("section-cylinder-oblique", &cylinder, [1.1, 2.], [1., 0.5]),
        ("section-graph", &shape, [0., 0.5], [1., 0.]),
        ("section-graph-backward", &shape, [0., 0.5], [-1., 0.]),
        ("section-saddle", &saddle, [0.35, 0.6], [1., 0.5]),
    ] {
        let record = solidcore_convert::surface(s).unwrap();
        let e = SurfaceEval::new(&record).unwrap();
        let d = e.partials(uv[0], uv[1]).unwrap();
        let n = unit(d[1][0].cross(d[0][1]));
        let w = unit(unit(d[1][0]) * mix[0] + unit(d[0][1]) * mix[1]);
        emit_section(name, normal_section(&d, n, w));
    }
    let mut d: Partials = [[Vec3::ZERO; 5]; 5];
    d[1][0] = Vec3::X;
    emit_section("section-degenerate", normal_section(&d, Vec3::Z, Vec3::X));
}

fn seams(k: &mut Kernel) {
    let graph = graph([0., 0., 1. / 12., 7. / 24., 0.75]);
    let plane = planar([0.; 3], [1., 0., 0.]);
    let slope: f64 = 0.3;
    let tilted = planar([0., 0., 0.1], [slope.cos(), 0., slope.sin()]);
    let section_domain = [[-1., 1.], [0., 1.]];
    let (plane, domain) = to_surface(k, &plane, section_domain);
    let (graph, graph_domain) = to_surface(k, &graph, [[0., 1.], [0., 1.]]);
    let (tilted, _) = to_surface(k, &tilted, section_domain);
    let line = Curve::from(Line::create_canonical(Vec3::new(0., 0.2, 0.), Vec3::new(0., 0.6, 0.)));
    let normal = Curve::from(Line::create_canonical(Vec3::new(0., 0.5, -0.25), Vec3::Z));
    for (name, curve, second, sense, t) in [
        ("seam-graph", &line, &graph, 1., 0.4),
        ("seam-opposed", &line, &graph, -1., 0.4),
        ("seam-gap-angle", &line, &tilted, 1., 0.3),
        ("seam-parallel-normal", &normal, &graph, 1., 0.25),
    ] {
        emit_seam(name, continuity_on_surfaces(k, curve, t, [(&plane, 1.), (second, sense)], [None; 2]).unwrap());
    }
    emit_seam("seam-same-graph-opposed",
        continuity_on_surfaces(k, &line, 0.4, [(&graph, 1.), (&graph, -1.)], [None; 2]).unwrap());

    let range = Extent1d::from_min_max(0.1, 0.9);
    let reverse = continuity_over_surfaces(k, &line, range, [0.85, 0.15], [(&plane, 1.), (&graph, 1.)], 4).unwrap();
    super::row("seam-reversed-part", [reverse.len() as f64].into_iter()
        .chain(reverse.iter().flat_map(|s| [s.edge_fraction].into_iter().chain(values(s.measure)))));
    let cusp = CurveRecord::Spline { knots: [vec![0.; 4], vec![1.; 4]].concat(),
        points: vec![[0., 0., 0.], [0., 1., 0.], [0., 0., 0.], [0., 1., 0.]] };
    let def = solidcore_convert::curve(&cusp).unwrap();
    let cusp = from_parameters(k, &def, [0., 1.]).unwrap();
    let sampled = continuity_over_surfaces(k, &cusp.curve, cusp.interval, [0., 1.], [(&plane, 1.), (&graph, 1.)], 5).unwrap();
    super::row("seam-cusp-stations", [sampled.len() as f64].into_iter().chain(sampled.iter().map(|s| s.edge_fraction)));
    super::row("seam-invalid", [
        flag(continuity_on_surfaces(k, &line, f64::NAN, [(&plane, 1.), (&graph, 1.)], [None; 2]).is_err()),
        flag(continuity_over_surfaces(k, &line, range, [0., f64::INFINITY], [(&plane, 1.), (&graph, 1.)], 4).is_err()),
    ]);

    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let a = face_on(k, &mut body, plane, &domain).unwrap();
    let a = upward_faceuse(&body, a).unwrap().unwrap();
    let mut separate = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let b = face_on(k, &mut separate, graph.clone(), &graph_domain).unwrap();
    let b = upward_faceuse(&separate, b).unwrap().unwrap();
    emit_seam("seam-between-bodies", continuity_on(k, &line, 0.4, [(&body, a), (&separate, b)], [None; 2]).unwrap());
    let b = face_on(k, &mut body, graph, &graph_domain).unwrap();
    let b = upward_faceuse(&body, b).unwrap().unwrap();
    let e = create_wire_edge_from_curve(k, &mut body, line, range).unwrap();
    emit_seam("seam-edge", continuity_at(k, &body, e, [a, b], 0.4, [None; 2]).unwrap());
    let samples = continuity_along(k, &body, e, [a, b], 3).unwrap();
    super::row("seam-edge-samples", [samples.len() as f64].into_iter()
        .chain(samples.iter().flat_map(|s| [s.edge_fraction].into_iter().chain(values(s.measure)))));
}

fn planar(origin: [f64; 3], u_axis: [f64; 3]) -> SurfaceRecord {
    SurfaceRecord::Plane { origin, u_axis, v_axis: [0., 1., 0.] }
}

fn to_surface(k: &Kernel, record: &SurfaceRecord, box_: [[f64; 2]; 2]) -> (Surface, solidcore::geom::extent2d::Extent2d) {
    let converted = solidcore_convert::surface(record).unwrap();
    surface_from_parameters(k, &converted, box_).unwrap()
}

fn unit(v: Vec3) -> Vec3 { v * (1. / v.length()) }

fn flag(value: bool) -> f64 { f64::from(u8::from(value)) }

fn emit_section(name: &str, section: Option<SectionJet>) {
    match section {
        Some(jet) => super::row(name, [1.].into_iter().chain(jet.values())),
        None => super::row(name, [0.]),
    }
}

fn emit_seam(name: &str, sample: Option<ContinuityAt>) {
    match sample {
        Some(station) => super::row(name, [1.].into_iter().chain(values(station))),
        None => super::row(name, [0.]),
    }
}

fn values(s: ContinuityAt) -> impl Iterator<Item = f64> {
    [s.point.x, s.point.y, s.point.z, s.feet[0].x, s.feet[0].y, s.feet[0].z, s.feet[1].x, s.feet[1].y, s.feet[1].z,
        s.uv[0].x, s.uv[0].y, s.uv[1].x, s.uv[1].y, s.gap, s.normal_angle].into_iter().chain(s.jumps)
}
