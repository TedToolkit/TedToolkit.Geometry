use solidcore::{Kernel, Vec3, geom::{extent3d::Extent3d, point_set::PointSet3d, pseudo_box::PseudoBox}, query::poly::PolyBrep};

pub(super) fn run() {
    let raw_normal = Vec3::new(1., 2., 3.);
    let [normal, axis_x, axis_y] = raw_normal.make_unit_ortho_vectors(None).unwrap();
    for (name, x, y, z, heights, chamfer, declared, axis) in [
        ("horizontal", Vec3::X, Vec3::Y, Vec3::Z, [0.; 6], 0.06, None, None),
        ("elevated", Vec3::X, Vec3::Y, Vec3::Z, [3.5; 6], 0.06, Some(Vec3::Z * 2.), None),
        ("oblique", axis_x, axis_y, normal, [7.5; 6], 0.06, Some(raw_normal), None),
        ("fitted", axis_x, axis_y, normal, [7.5; 6], 0.06, None, None),
        ("far", axis_x, axis_y, normal, [2e5, -2e5, -3e5, 4e5, 3e5, -4e5], 0.08, Some(raw_normal), Some(raw_normal)),
    ] {
        capture(name, footprint(x, y, z, heights, chamfer), 1e-9, declared, axis);
    }

    let line: Vec<_> = [-3., -2., 0., 1., 4., 8.].into_iter().map(|t| Vec3::new(12., -5., 2.) + Vec3::new(2., 1., 3.) * t).collect();
    capture("line", line.clone(), 1e-6, None, None);
    capture("line-constrained", line, 1e-6, None, Some(Vec3::Z * 2.));
    capture("scattered", vec![Vec3::new(-3., -2., 0.), Vec3::new(3., -2., 1.), Vec3::new(2., 2., -1.),
        Vec3::new(-3., 2., 1.), Vec3::new(-0.7, 0.5, 3.5), Vec3::new(0., 0., -2.5)], 1e-9, None, None);
    capture("point", vec![Vec3::new(-7., 3., 6.); 3], 0., None, None);

    let mut empty = PointSet3d::new(vec![], 0., None);
    let empty_box = empty.tight_pbox(None).unwrap();
    assert!(empty_box.interval(0).unwrap().min() > empty_box.interval(0).unwrap().max());
    let empty_center = empty.centroid();
    super::row("point-box-empty", [empty_center.x, empty_center.y, empty_center.z]);

    let center = Vec3::new(37., -11., 29.);
    for count in [50, 100, 103, 150] {
        let mut points = Vec::new();
        for i in 0..count / 2 {
            let delta = Vec3::new((i + 1) as f64, (i % 7) as f64, 0.);
            points.extend([center + delta, center - delta]);
        }
        if count % 2 == 1 { points.push(center); }
        let mut direct = PointSet3d::new(points.clone(), 1e-9, None);
        let average = direct.centroid();
        let _ = direct.bbox(None).unwrap();
        let after_box = direct.centroid();
        super::row(&format!("point-box-centroid-{count}"), [average.x, average.y, average.z, after_box.x, after_box.y, after_box.z]);
    }

    let k = Kernel::default();
    let mut poly = PolyBrep::new(&k, 1e-5);
    let vertices = [Vec3::new(0., 0., 2.), Vec3::new(4., 0., 2.), Vec3::new(3., 3., 2.), Vec3::new(-1., 1., 2.)];
    for (point, tolerance) in vertices.into_iter().zip([0.125, 0.25, 0.0625, 0.5]) {
        let vertex = poly.add_vertex(&k, point, 1e-5).unwrap();
        poly.vertex_set_tolerance(vertex, tolerance, false).unwrap();
    }
    let body_bounds = poly.calculate_bounding_box(false, None, true, None).unwrap();
    let center = body_bounds.centroid.unwrap();
    let mut row = extent_row(body_bounds.normal_box);
    row.extend([center.x, center.y, center.z]);
    super::row("polygon-body-vertex-bounds", row);

    let mut points = Vec::new();
    let mut fixed_z = Vec3::new(0., 0., 3.);
    let fitted = poly.calculate_bounding_box(true, Some(&mut points), true, Some(&mut fixed_z)).unwrap();
    assert_eq!(points, vertices);
    assert_eq!(fixed_z, Vec3::Z);
    super::row("polygon-body-point-bounds", box_row(fitted.normal_box, fitted.centroid.unwrap(), &fitted.pseudo_box.unwrap()));
}

fn capture(name: &str, points: Vec<Vec3>, tolerance: f64, mut normal: Option<Vec3>, mut axis: Option<Vec3>) {
    let mut set = PointSet3d::new(points.clone(), tolerance, normal.as_mut());
    let extents = set.bbox(axis.as_mut()).unwrap();
    let oriented = set.tight_pbox(axis.as_mut()).unwrap();
    assert!(points.iter().all(|&point| oriented.contains_point(point, 1e-7)));
    super::row(&format!("point-box-{name}"), box_row(extents, set.centroid(), &oriented));
}

fn extent_row(bounds: Extent3d) -> Vec<f64> {
    let (min, max) = (bounds.min(), bounds.max());
    vec![min.x, min.y, min.z, max.x, max.y, max.z]
}

fn box_row(bounds: Extent3d, centroid: Vec3, oriented: &PseudoBox) -> Vec<f64> {
    let mut row = extent_row(bounds);
    let x = oriented.interval(0).unwrap().length();
    let y = oriented.interval(1).unwrap().length();
    let z = oriented.interval(2).unwrap().length();
    let axis = oriented.basis()[2];
    row.extend([centroid.x, centroid.y, centroid.z, x.min(y), x.max(y), z, oriented.xy_area(), axis.x, axis.y, axis.z]);
    row
}

fn footprint(x: Vec3, y: Vec3, z: Vec3, heights: [f64; 6], chamfer: f64) -> Vec<Vec3> {
    let (sin, cos) = 0.08_f64.sin_cos();
    let rotate = |u: f64, v: f64| (u * cos - v * sin, u * sin + v * cos);
    [rotate(-10., 1.), rotate(10., -1.), rotate(-10., -1.), (5., 2.), rotate(0., -1.),
        (5. + chamfer.cos(), 2. - chamfer.sin())].into_iter().zip(heights)
        .map(|((u, v), height)| x * u + y * v + z * height).collect()
}
