use std::error::Error;

use solidcore::Vec3;
use solidcore::nurbs::geom::{LinePlaneIsect, LineSeg, Plane, dist_signed_pt_plane, isect_line_line, isect_line_plane,
    plane_pt_normal_to_implicit, project_pt_line, project_pt_plane};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let plane = Plane::new(Vec3::new(0., 0., 2.), Vec3::new(0., 0., 5.));
    for (key, direction, bounded) in [
        ("plane-inside", Vec3::new(2., -1., 4.), true),
        ("plane-outside", Vec3::Z, true),
        ("plane-unbounded", Vec3::Z, false),
        ("plane-endpoint", Vec3::new(3., -4., 2.), true),
        ("parallel", Vec3::X, false),
        ("near-parallel", Vec3::new(1., 0., 5e-10), false),
    ] {
        emit_location(key, isect_line_plane(LineSeg::new(Vec3::ZERO, direction, bounded), plane)?);
    }
    for (key, point, bounded) in [
        ("project-inside", Vec3::new(2., 4., 5.), true),
        ("project-outside", Vec3::new(6., 4., 5.), true),
        ("project-unbounded", Vec3::new(6., 4., 5.), false),
    ] {
        let line = LineSeg::new(Vec3::new(1., 1., 2.), Vec3::new(4., 0., 0.), bounded);
        emit_location(key, project_pt_line(line, point)?);
    }

    let first = LineSeg::new(Vec3::ZERO, Vec3::new(4., 0., 0.), true);
    for (key, origin, direction) in [
        ("skew", Vec3::new(2., -3., 5.), Vec3::new(0., 6., 0.)),
        ("cross", Vec3::new(4., -3., 0.), Vec3::new(0., 6., 0.)),
        ("outside", Vec3::new(6., -3., 0.), Vec3::new(0., 6., 0.)),
        ("pair-parallel", Vec3::Y, Vec3::new(1., 1e-7, 0.)),
    ] {
        match isect_line_line(first, LineSeg::new(origin, direction, true))? {
            Some(hit) => print_row(&format!("spatial-line-{key}"), [1., hit.t1, hit.t2, hit.p.x, hit.p.y, hit.p.z]),
            None => print_row(&format!("spatial-line-{key}"), [0.]),
        }
    }

    let origin = Vec3::new(1., 2., 3.);
    let normal = Vec3::new(0., 3., 4.);
    let point = Vec3::new(4., -3., 9.);
    let projected = project_pt_plane(Plane::new(origin, normal), point)?;
    let [a, b, c, d] = plane_pt_normal_to_implicit(origin, normal)?;
    print_row("spatial-line-plane-projection", [
        projected.x, projected.y, projected.z, a, b, c, d, dist_signed_pt_plane(a, b, c, d, point),
    ]);
    let point_line = LineSeg::new(Vec3::ZERO, Vec3::ZERO, false);
    print_row("spatial-line-refusals", [
        isect_line_plane(point_line, plane).is_err(),
        isect_line_line(first, point_line).is_err(),
        project_pt_line(point_line, Vec3::X).is_err(),
        project_pt_plane(Plane::new(Vec3::ZERO, Vec3::ZERO), Vec3::X).is_err(),
    ].map(|flag| f64::from(u8::from(flag))));
    Ok(())
}

fn emit_location(key: &str, location: LinePlaneIsect) {
    let row = match location {
        LinePlaneIsect::Parallel => vec![0.],
        LinePlaneIsect::OutOfBounds { t } => vec![1., t],
        LinePlaneIsect::Hit { p, t } => vec![2., t, p.x, p.y, p.z],
    };
    print_row(&format!("spatial-line-{key}"), row);
}
