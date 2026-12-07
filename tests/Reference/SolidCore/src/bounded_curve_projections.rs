use solidcore::eval::CurveEval;
use solidcore_ops::conic_projection::Projection;
use solidcore_ops::spline_projection::{PlanarPiece, circle_edge, has_parallel_projection, project_curve, project_edges, projected_edge};
use solidcore_record::brep::{Brep, Curve, Edge, Frame, Vertex};
use solidcore_record::{Plane, Vec3};

const TOL: f64 = 1e-6;
const TARGET: Plane = Plane { origin: Vec3::new(1., -2., 0.5), ..Plane::XY };

pub(super) fn run() {
    let span = [0.2, 0.85];
    let curved = spline(false);
    let flat = spline(true);
    let curved_ends = span.map(|t| point(&curved, t));
    let flat_ends = span.map(|t| point(&flat, t));
    for forward in [true, false] {
        let ends = if forward { curved_ends } else { [curved_ends[1], curved_ends[0]] };
        let image = project_curve(&curved, span, forward, ends, &TARGET, TOL, &mut 262_144).unwrap();
        let mut data: Vec<f64> = ends.into_iter().flat_map(coords).collect();
        data.extend(sampled_spline(&image));
        super::row(if forward { "bounded-projection-forward" } else { "bounded-projection-reverse" }, data);
    }

    // A record-only edge lookup also distinguishes a valid ID and bad endpoint coordinates.
    let mut body = empty_body();
    add_edge(&mut body, curved.clone(), span, curved_ends);
    add_edge(&mut body, flat, span, flat_ends);
    add_edge(&mut body, curved, span, [curved_ends[0], curved_ends[1] + Vec3::X]);
    super::row("bounded-projection-eligibility", [0, 1, 99].map(|edge| f64::from(has_parallel_projection(&body, &TARGET, edge, TOL))));
    let selected = project_edges(&body, &TARGET, &[1, 99, 0, 1, 2], TOL);
    let mut data: Vec<f64> = selected.iter().map(|item| f64::from(item.is_some())).collect();
    for image in selected.into_iter().flatten() {
        data.extend(sampled_spline(&image));
    }
    super::row("bounded-projection-edge-batch", data);

    let frame = Frame { origin: [4., -3., 1.], x_axis: [1., 0., 0.], y_axis: [0., 0.8, 0.6] };
    let ellipse = Curve::Ellipse { frame: frame.clone(), radii: [2., 5.] };
    let whole = [0., std::f64::consts::TAU];
    let mut body = empty_body();
    add_edge(&mut body, ellipse.clone(), whole, whole.map(|t| point(&ellipse, t)));
    let projected = projected_edge(&body, &TARGET, 0, TOL, 64, 1e6).unwrap().unwrap();
    let [Projection::Ellipse { center, major, minor }] = projected.as_slice() else { panic!("expected a full ellipse") };
    super::row("bounded-projection-ellipse", [center.x, center.y, major.x - center.x, major.y - center.y, *minor]);

    let source = solidcore_convert::frame(&frame);
    let target = solidcore_convert::plane(&TARGET);
    let arc = |start, sweep| solidcore::prism::read::PlanarPiece::Seg(solidcore::prism::profile::Seg2::Arc {
        center: solidcore::math::Vec2::new(0., 0.), radius: 2., start, sweep,
    });
    let projected = solidcore::curve::conic_projection::project_arcs(&target, &source, &[arc(0.25, 0.85)], 1e6).unwrap().unwrap();
    let [solidcore::curve::conic_projection::Projection::Conic { a, apex, b, rho }] = projected.as_slice()
        else { panic!("expected one rational arc") };
    super::row("bounded-projection-circle-arc", [a.x, a.y, apex.x, apex.y, b.x, b.y, *rho / (1. - *rho)]);

    let edge_on = solidcore_convert::plane(&Plane::XZ);
    let xy = solidcore_convert::plane(&Plane::XY);
    let projected = solidcore::curve::conic_projection::project_arcs(&xy, &edge_on, &[arc(0., std::f64::consts::TAU)], 1e6)
        .unwrap().unwrap();
    let [solidcore::curve::conic_projection::Projection::Line(a, b)] = projected.as_slice() else { panic!("expected line extent") };
    super::row("bounded-projection-edge-on", [a.x.min(b.x), a.x.max(b.x), a.y, b.y]);
    recognition();
}

fn recognition() {
    let tilted = Plane { origin: Vec3::new(1., 2., 3.), x: Vec3::new(0.6, 0.8, 0.), y: Vec3::new(-0.48, 0.36, 0.8) };
    let full = [2., 6.];
    let partial = [2.12, 2.72];
    let circle = conic_net(2., 2.);
    let mut body = empty_body();
    add_edge(&mut body, circle.clone(), full, full.map(|t| point(&circle, t)));
    add_edge(&mut body, circle.clone(), partial, partial.map(|t| point(&circle, t)));
    for (name, target) in [("full-circle", TARGET), ("tilted-circle", tilted)] {
        let projections = circle_edge(&body, &target, 0, TOL, 1e6).unwrap().unwrap();
        write_ellipse(name, &projections);
    }

    let arcs = circle_edge(&body, &tilted, 1, TOL, 1e6).unwrap().unwrap();
    let [Projection::Conic { a, apex: _, b, rho }] = arcs.as_slice() else { panic!("expected one partial conic") };
    super::row("conic-recognition-partial-circle", [a.x, a.y, b.x, b.y, 2. * (*rho / (1. - *rho)).acos()]);

    let Curve::RationalSpline { mut knots, mut homogeneous } = circle.clone() else { unreachable!() };
    for t in [2.125, 2.125, 2.1875, 2.1875] {
        (knots, homogeneous) = solidcore::curve::spline_projection::insert_knot(2, &knots, &homogeneous, t).unwrap();
    }
    let center = knots.iter().position(|t| *t == 2.125).unwrap();
    homogeneous[center][2] += 0.01 * homogeneous[center][3];
    let bump = Curve::RationalSpline { knots, homogeneous };
    add_edge(&mut body, bump.clone(), full, full.map(|t| point(&bump, t)));
    let max_station_gap = (0..=16).map(|i| {
        let t = 2. + f64::from(i) / 4.;
        let (a, b) = (point(&circle, t), point(&bump, t));
        (a.x - b.x).hypot(a.y - b.y).hypot(a.z - b.z)
    }).fold(0., f64::max);
    super::row("conic-recognition-perturbed", [f64::from(circle_edge(&body, &tilted, 2, TOL, 1e6).unwrap().is_some()),
        max_station_gap, point(&bump, 2.15625).z]);

    let frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let label = Curve::Ellipse { frame: frame.clone(), radii: [3., 2.] };
    let ellipse = conic_net(3., 2.);
    let mut body = empty_body();
    add_edge(&mut body, label.clone(), full, full.map(|t| point(&ellipse, t)));
    body.edges[0].nurbs = Some(ellipse.clone());
    let projection = projected_edge(&body, &tilted, 0, TOL, 64, 1e6).unwrap().unwrap();
    write_ellipse("labelled", &projection);
    add_edge(&mut body, label, [3., 5.], [3., 5.].map(|t| point(&ellipse, t)));
    body.edges[1].nurbs = Some(ellipse.clone());
    let cropped = projected_edge(&body, &tilted, 1, TOL, 64, 1e6).unwrap().unwrap();
    add_edge(&mut body, Curve::Ellipse { frame, radii: [4., 2.] }, full, full.map(|t| point(&ellipse, t)));
    body.edges[2].nurbs = Some(ellipse);
    super::row("conic-recognition-label-eligibility", [
        f64::from(cropped.iter().any(|p| matches!(p, Projection::Ellipse { .. }))),
        f64::from(projected_edge(&body, &tilted, 2, TOL, 64, 1e6).is_err()),
    ]);
}

fn conic_net(a: f64, b: f64) -> Curve {
    let points = [[a, 0.], [a, b], [0., b], [-a, b], [-a, 0.], [-a, -b], [0., -b], [a, -b], [a, 0.]];
    Curve::RationalSpline {
        knots: vec![2., 2., 2., 3., 3., 4., 4., 5., 5., 6., 6., 6.],
        homogeneous: points.into_iter().enumerate().map(|(i, [x, y])| {
            let w = if i % 2 == 0 { 1. } else { std::f64::consts::FRAC_1_SQRT_2 };
            [x * w, y * w, 0., w]
        }).collect(),
    }
}

fn write_ellipse(name: &str, projections: &[Projection]) {
    let [Projection::Ellipse { center, major, minor }] = projections else { panic!("expected full ellipse") };
    super::row(&format!("conic-recognition-{name}"), [center.x, center.y, major.x - center.x, major.y - center.y, *minor]);
}

fn spline(flat: bool) -> Curve {
    let points = [[0., 0., 2.], [1., 3., 4.], [4., -2., 0.], [7., 2., 2.]];
    Curve::RationalSpline {
        knots: vec![0., 0., 0., 0., 1., 1., 1., 1.],
        homogeneous: points.into_iter().zip([1., 2., 0.8, 1.5]).map(|([x, y, z], w)|
            [x * w, y * w, if flat { 2. * w } else { z * w }, w]).collect(),
    }
}

fn sampled_spline(pieces: &[PlanarPiece]) -> Vec<f64> {
    let [PlanarPiece::Spline(s)] = pieces else { panic!("expected one exact spline") };
    let controls = s.points.iter().enumerate().map(|(i, p)| {
        let w = s.weights.get(i).copied().unwrap_or(1.);
        [p.x * w, p.y * w, 0., w]
    }).collect();
    let curve = Curve::RationalSpline { knots: s.knots.clone(), homogeneous: controls };
    let lo = s.knots[s.degree];
    let hi = s.knots[s.points.len()];
    [0., 0.2, 0.5, 0.8, 1.].into_iter().flat_map(|f| {
        let p = point(&curve, lo + f * (hi - lo));
        [p.x, p.y]
    }).collect()
}

fn point(curve: &Curve, t: f64) -> Vec3 {
    let kernel_curve = solidcore_convert::curve(curve).unwrap();
    solidcore_convert::record_vec3(CurveEval::new(&kernel_curve).unwrap().point(t).unwrap())
}

fn empty_body() -> Brep {
    Brep { version: 1, tolerance: TOL, regions: vec![], shells: vec![], faces: vec![], edges: vec![], vertices: vec![] }
}

fn add_edge(body: &mut Brep, curve: Curve, interval: [f64; 2], ends: [Vec3; 2]) {
    let first = body.vertices.len() as u32;
    body.vertices.extend(ends.map(|p| Vertex { point: coords(p), tolerance: TOL }));
    body.edges.push(Edge { curve, nurbs: None, interval, vertices: [first, first + 1], tolerance: TOL, uses: vec![] });
}

fn coords(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
