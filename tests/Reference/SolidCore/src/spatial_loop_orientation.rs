use solidcore::{
    Brep, FaceId, Kernel, Point3,
    boolean::api_brep::boolean_difference,
    geom::{extent2d::Extent2d, vector2d::{Point2, Vec2}},
    nurbs::{b_spline_surface::SurfParamType, b_spline_surface_n_lib::p2::OrientType},
    primitive::api_primitives::{create_box, create_cylinder},
    topology::face::{p2::{check_seam_crossing, loops, surface}, p3::compute_loop_orientation_3d},
};

pub(super) fn capture(k: &mut Kernel) {
    let (bowl, face, _, _) = super::fixture::holed_bowl(k).unwrap();
    super::super::row("spatial-loop-winding-bowl", read_loops(k, &bowl, face));

    let plate = create_box(k, Point3::ZERO, 3000., 1000., 10.).unwrap();
    let pin = create_cylinder(k, Point3::new(1500., 500., -1.), 0.002, 12.).unwrap();
    let drilled = boolean_difference(k, plate, pin).unwrap();
    let top = drilled.face_list().iter().copied().find(|&face| {
        let edges = solidcore::topology::face::p4::edges(&drilled, face, None, false, None).unwrap();
        !edges.is_empty() && edges.iter().all(|&e| {
            let edge = drilled.edge(e).unwrap();
            edge.vertices.iter().all(|&v| (solidcore::topology::vertex::point(&drilled, v).unwrap().z - 10.).abs() < 1e-9)
        })
    }).unwrap();
    super::super::row("spatial-loop-winding-tiny-hole", read_loops(k, &drilled, top));

    let cylinder = create_cylinder(k, Point3::ZERO, 1., 2.).unwrap();
    let belt = cylinder.face_list().iter().copied().find(|&face| {
        let s = surface(&cylinder, face).unwrap().unwrap();
        let range = s.natural_uv_domain_with_nurb(k).unwrap();
        [SurfParamType::U, SurfParamType::V].iter().any(|&axis| s.is_closed(k, &range, axis, None, false).unwrap().0)
    }).unwrap();
    super::super::row("spatial-loop-winding-cylinder", read_loops(k, &cylinder, belt));

    let domain = Extent2d::from_bounds(2., -3., 6., 1.);
    for (name, a, b, close_u, close_v) in [
        ("u-forward", Point2::new(5.9, -0.5), Point2::new(2.1, -0.4), true, false),
        ("u-reverse", Point2::new(2.1, -0.4), Point2::new(5.9, -0.5), true, false),
        ("both", Point2::new(5.9, -2.9), Point2::new(2.1, 0.9), true, true),
        ("interior", Point2::new(2.2, -0.5), Point2::new(5.7, -0.4), true, true),
    ] {
        let mut previous = a;
        let mut shift = Vec2::new(0.0, 0.0);
        let crossed = check_seam_crossing(&mut previous, b, &domain, close_u, close_v, &mut shift);
        super::super::row(&format!("spatial-loop-seam-{name}"), vec![u8::from(crossed) as f64, b.x + shift.x, b.y + shift.y]);
    }
}

fn read_loops(k: &Kernel, body: &Brep, face: FaceId) -> Vec<f64> {
    let mut values: Vec<_> = loops(body, face, false, None).unwrap().into_iter().map(|id| {
        let mut bounds = Extent2d::new();
        let orientation = match compute_loop_orientation_3d(k, body, face, id, Some(&mut bounds)).unwrap() {
            OrientType::Same => 1.,
            OrientType::Opposite => -1.,
            _ => 0.,
        };
        [orientation, bounds.x_length(), bounds.y_length()]
    }).collect();
    values.sort_by(|a, b| (b[1] + b[2]).total_cmp(&(a[1] + a[2])));
    values.into_iter().flatten().collect()
}
