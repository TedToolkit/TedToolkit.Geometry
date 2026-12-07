use solidcore_ops::conic_projection::{Projection, plane_relation, project_control, project_points};
use solidcore_ops::spline_projection::{PlanarSpline, split_spline};
use solidcore_record::{Plane, Vec2, Vec3};

pub(super) fn run() {
    let probes = [Vec2::new(0., 0.), Vec2::new(8., 2.), Vec2::new(-4., 3.), Vec2::new(2., -1.)];
    let flat = probes.map(|p| Vec2::new(p.x, 0.));
    let tilt = Plane { origin: Vec3::new(3., -2., 1.), x: Vec3::X, y: Vec3::new(0., 0.8, 0.6) };
    let shifted = Plane { origin: Vec3::new(1., 2., 3.), ..Plane::XY };
    let flipped = Plane { y: -Vec3::Y, ..shifted };
    let knots = [-1., -1., -1., -1., 2., 2., 2., 2.];
    let weights = [1., 2., 0.5, 1.];
    for (name, source, target, points, weights, collapse) in [
        ("tilted", tilt, shifted, &probes, &weights[..], true),
        ("linear", Plane::XZ, Plane::XY, &probes, &[][..], true),
        ("linear-keep", Plane::XZ, Plane::XY, &probes, &[][..], false),
        ("point", Plane::XY, Plane::YZ, &flat, &[][..], true),
        ("flipped", Plane::XY, flipped, &probes, &[][..], true),
    ] {
        let relation = plane_relation(&source, &target);
        let results = project_control(&source, &target, points, 3, Some((&knots, weights)), collapse, 1e6).unwrap();
        let mut data = vec![f64::from(relation.parallel), f64::from(relation.edge_on), f64::from(relation.flip)];
        data.extend(project_points(&source, &target, points).into_iter().flat_map(|p| [p.x, p.y]));
        match &results[0] {
            Projection::Line(a, b) => data.extend([1., a.x, a.y, b.x, b.y]),
            Projection::Point(p) => data.extend([2., p.x, p.y, p.x, p.y]),
            Projection::Spline { .. } => data.push(0.),
            _ => panic!("unexpected projected representation"),
        }
        super::row(&format!("planar-spline-{name}"), data);
    }

    let spline = PlanarSpline {
        degree: 2, knots: vec![-2., -2., -2., -1., 0., 0., 1., 3., 4., 4., 4.],
        points: (0..8).map(|i| Vec2::new(i as f64, ((i * i + 1) % 5) as f64)).collect(),
        weights: vec![1., 2., 3., 1., 0.5, 2.5, 1.5, 1.],
    };
    for limit in [3, 4, 8] {
        let pieces = split_spline(&spline, limit).unwrap();
        let mut data = vec![pieces.len() as f64];
        for p in pieces {
            data.push(p.points.len() as f64);
            data.extend(p.knots);
            data.extend(p.points.into_iter().zip(p.weights).flat_map(|(p, w)| [p.x, p.y, w]));
        }
        super::row(&format!("planar-spline-split-{limit}"), data);
    }
    super::row("planar-spline-split-invalid", [f64::from(split_spline(&spline, 2).is_err())]);
}
