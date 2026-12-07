use solidcore::{
    Brep, Kernel, Point3, Result, Vec3,
    curve::{curve::Curve, ellipse::Ellipse, line::Line},
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d},
    math::Point2,
    mass::integrator::properties::{brep_area, edge_length},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::CPoint},
    primitive::api_primitives::{create_box, create_cylinder, create_plane},
    surface::{plane::Plane, surface::Surface},
    topology::{brep::{cutting::cut, p1, p2::{ArenaNotifyState, is_manifold_solid}, p3::new_brep,
        p5::create_wire_edge_from_curve, p8::{FaceBuildEnv, create_face_from_surface}, p9::make_shell_vertex,
        validation::{CheckLevel, check_brep}}, brep_cache::{CacheObject, arena_identity}, edge,
        topology_traverser::Marks, vertex},
};

fn main() -> Result<()> {
    let mut k = Kernel::default();
    for (key, origin, normal) in [
        ("mid", Point3::new(0., 0., 1.5), Vec3::Z),
        ("oblique", Point3::new(0., 0., 1.5), Vec3::new(0.4, 0.7, 1.)),
        ("outside-retain", Point3::new(0., 0., 5.), Vec3::Z),
        ("outside-remove", Point3::new(0., 0., -2.), Vec3::Z),
        ("coplanar", Point3::ZERO, Vec3::Z),
        ("reversed", Point3::new(0., 0., 1.5), -Vec3::Z),
    ] {
        let mut b = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
        capture(&mut k, &mut b, key, origin, normal)?;
    }
    let mut cylinder = create_cylinder(&mut k, Point3::ZERO, 1.5, 4.)?;
    capture(&mut k, &mut cylinder, "cylinder", Point3::new(0., 0., 2.), Vec3::Z)?;
    let mut sheet = create_plane(&mut k, Point3::ZERO, 2., 3.)?;
    capture(&mut k, &mut sheet, "sheet", Point3::new(1., 0., 0.), Vec3::X)?;

    for (key, height) in [("loose-cube-cut", 1.), ("loose-cube-miss", 8.)] {
        let mut loose = loose_cube(&mut k)?;
        capture(&mut k, &mut loose, key, Point3::new(0., 0., height), Vec3::Z)?;
    }
    for (key, height) in [("mixed-cut", 1.5), ("mixed-no-faces", -2.)] {
        let mut mixed = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
        for (start, end) in [
            (Point3::new(4., 0., height - 2.), Point3::new(4., 0., height + 2.)),
            (Point3::new(5., 0., height), Point3::new(5., 0., height + 2.)),
            (Point3::new(6., 0., height + 1.), Point3::new(6., 0., height + 2.)),
        ] {
            let line = Curve::from(Line::create_line_segment(3, start, end, None)?);
            let interval = line.natural_interval();
            create_wire_edge_from_curve(&mut k, &mut mixed, line, interval)?;
        }
        for z in [height - 1., height, height + 1.] {
            let mut state = ArenaNotifyState::new(&mixed);
            let mut env = state.env(None);
            make_shell_vertex(&mut mixed, None, Point3::new(8., 0., z), &mut env)?;
        }
        capture(&mut k, &mut mixed, key, Point3::new(0., 0., height), Vec3::Z)?;
    }

    for (key, a, b) in [
        ("wire-cross", -2., 2.), ("wire-cross-reversed", 2., -2.), ("wire-negative", -3., -1.),
        ("wire-positive", 1., 3.), ("wire-touch", 0., 2.), ("wire-coplanar", 0., 0.),
    ] {
        let line = Curve::from(Line::create_line_segment(3, Point3::new(a, 0., 0.), Point3::new(b, 1., 0.), None)?);
        capture_wire(&mut k, key, line)?;
    }
    let circle = Ellipse::create_canonical_circle(&k, &Axis2Placement::IDENTITY, 2., None, None)?;
    capture_wire(&mut k, "wire-circle", Curve::from(circle))?;
    let net = vec![CPoint::new(2., 0., 0., 1.), CPoint::new(-5., 1.25, 0., 1.25), CPoint::new(2., 2., 0., 1.)];
    let rational = BSplineCurve::from_nurb(crv_basic::Curve::new(net, 2, vec![2., 2., 2., 4., 4., 4.])?, 3, true);
    capture_wire(&mut k, "wire-rational", Curve::from(rational))?;

    let mut b = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    let refused = cut(&mut k, &mut b, Point3::ZERO, Vec3::ZERO).is_err();
    println!("zero-normal\t{}\t{}", u8::from(refused), p1::faces(&b, None)?.len());
    let refused = cut(&mut k, &mut b, Point3::ZERO, Vec3::new(1e-13, 0., 0.)).is_err();
    println!("short-normal\t{}\t{}", u8::from(refused), p1::faces(&b, None)?.len());
    Ok(())
}

// Replays tests/cut_stitch_under_kernel_callbacks.rs with a native topology snapshot.
fn loose_cube(k: &mut Kernel) -> Result<Brep> {
    let mut body = new_brep(k, 1e-5, 1e-5)?;
    let domain = Extent2d::from_points(Point2::new(-5., -5.), Point2::new(5., 5.));
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        for sign in [1., -1.] {
            let normal = axis * sign;
            let surface = Surface::from(Plane::from_normal(normal * 5., normal));
            let mut state = ArenaNotifyState::new(&body);
            let mut env = state.env(None);
            let mut marks = Marks::default();
            let this_face = |face| arena_identity(CacheObject::Face(face));
            let mut build = FaceBuildEnv { env: &mut env, marks: &mut marks, this_face: &this_face };
            create_face_from_surface(k, &mut body, Some(surface), &domain, &mut build)?;
        }
    }
    Ok(body)
}

fn capture_wire(k: &mut Kernel, key: &str, curve: Curve) -> Result<()> {
    let mut body = new_brep(k, 1e-5, 1e-5)?;
    let interval = curve.natural_interval();
    create_wire_edge_from_curve(k, &mut body, curve, interval)?;
    capture(k, &mut body, key, Point3::ZERO, Vec3::X)
}

fn capture(k: &mut Kernel, b: &mut Brep, key: &str, origin: Point3, normal: Vec3) -> Result<()> {
    cut(k, b, origin, normal)?;
    let valid = check_brep(k, b, CheckLevel::Level2)?.is_valid();
    let faces = p1::faces(b, None)?.len();
    let edges = p1::edges(b, None)?;
    let vertices = p1::vertices(b, None)?;
    let area = if faces == 0 { 0. } else { brep_area(k, b, 1e-9)? };
    let mut on_plane = 0;
    let mut on_plane_length = 0.0;
    for &id in &edges {
        let interval = edge::interval(b, id)?;
        let curve = edge::curve(b, id)?.expect("a cut edge needs a spatial curve");
        let mut contained = true;
        for fraction in [0., 0.25, 0.5, 0.75, 1.] {
            let p = curve.evaluate_point(k, interval.evaluate(fraction))?;
            contained &= (p - origin).dot(normal).abs() <= 1e-8;
        }
        if contained {
            on_plane += 1;
            on_plane_length += edge_length(k, b, id, 1e-9)?;
        }
    }
    print!("{key}\t{faces}\t{}\t{}\t{}\t{}\t{on_plane}\t{on_plane_length:.17e}\t{area:.17e}",
        edges.len(), vertices.len(), u8::from(is_manifold_solid(b)?), u8::from(valid));
    for id in vertices {
        let Point3 { x, y, z } = vertex::point(b, id)?;
        print!("\t{x:.17e}\t{y:.17e}\t{z:.17e}");
    }
    println!();
    Ok(())
}
