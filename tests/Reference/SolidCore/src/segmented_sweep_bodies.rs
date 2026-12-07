use solidcore_ops::sweep::{sweep_placed, Curve, SweepFrame, SweepRoute};
use solidcore_record::brep::Surface;
use std::f64::consts::{FRAC_PI_2 as Q, TAU};

const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const DOWN_Y: [f64; 3] = [0., -1., 0.];
const DOWN_Z: [f64; 3] = [0., 0., -1.];

pub(super) fn run() {
    let disc = [arc([0.; 3], X, Y, 0.5, TAU)];
    let bent = [line([0.; 3], [4., 0., 0.]), arc([4., 2., 0.], Z, DOWN_Y, 2., Q)];
    let longer = [bent[0].clone(), bent[1].clone(), line([6., 2., 0.], [6., 3., 0.])];
    let spatial = [bent[0].clone(), bent[1].clone(), arc([6., 2., 2.], X, DOWN_Z, 2., Q)];
    let short = polygon(&[[0.; 3], [0., 1., 0.], [0., 1., 1.], [0., 0.00017, 1.], [0., 0., 1.]]);
    let rectangle = polygon(&[[0., -0.5, -0.25], [0., 0.5, -0.25], [0., 0.5, 0.25], [0., -0.5, 0.25]]);
    let annulus = [disc[0].clone(), arc([0.; 3], X, Y, 0.25, TAU)];
    let shifted = [arc([0., 0.25, 0.1], X, Y, 0.375, TAU)];
    let open = [line([0., 0., -0.5], [0., 0., 0.5])];
    for (name, section, path, cap) in [
        ("disc-cap", disc.as_slice(), bent.as_slice(), true),
        ("disc-open", &disc, &bent, false),
        ("disc-three", &disc, &longer, true),
        ("disc-spatial", &disc, &spatial, true),
        ("short-edge", &short, &bent, false),
        ("rectangle", &rectangle, &bent, true),
        ("annulus", &annulus, &bent, true),
        ("shifted", &shifted, &longer, true),
        ("open-section", &open, &bent, false),
    ] {
        capture(name, section, path, cap);
    }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn arc(center: [f64; 3], axis: [f64; 3], reference: [f64; 3], radius: f64, end: f64) -> Curve {
    Curve::Arc { center, axis, reference, radius, start: 0., end }
}

fn polygon(points: &[[f64; 3]]) -> Vec<Curve> {
    (0..points.len()).map(|i| line(points[i], points[(i + 1) % points.len()])).collect()
}

fn capture(name: &str, section: &[Curve], path: &[Curve], cap: bool) {
    let (body, _, route) = sweep_placed(section, path, SweepFrame::Follow, cap)
        .unwrap_or_else(|err| panic!("segmented sweep {name}: {err:?}"));
    assert_eq!(route, SweepRoute::Segments);
    let (record, _) = body.to_record().unwrap();
    let (lo, hi) = body.bounds().unwrap();
    let lamina = record.edges.iter().filter(|e| e.uses.len() == 1).count();
    let short = record.edges.iter().filter(|e| {
        let [a, b] = e.vertices.map(|id| record.vertices[id as usize].point);
        let squared: f64 = (0..3).map(|i| (a[i] - b[i]).powi(2)).sum();
        squared > 1e-16 && squared < 4e-8
    }).count();
    let planes = record.faces.iter().filter(|f| matches!(f.surface, Surface::Plane { .. })).count();
    let area = body.area(1e-7).unwrap();
    let volume = if cap { body.volume(1e-7).unwrap() } else { 0. };
    let mut values = vec![record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
        record.regions.len() as f64, lamina as f64, short as f64, planes as f64, area, volume];
    values.extend(lo);
    values.extend(hi);
    super::row(&format!("sweep-body-{name}"), values);
}
