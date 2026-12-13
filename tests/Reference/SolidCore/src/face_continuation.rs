//! Replays the analytic face proof and its ordered pick expansion.

use solidcore::{
    Brep, Kernel, Vec3,
    blend::fillet_executive::api::create_face_from_surface,
    boolean::api_brep::boolean_difference,
    geom::{extent2d::Extent2d, tol},
    math::{Point3, Vec2},
    primitive::api_primitives::{create_box, create_cylinder},
    query::faces_continue::{Continues, faces_continue},
    surface::{
        cone::Cone,
        plane::Plane,
        sphere::Sphere,
        surface::Surface,
        torus::Torus,
    },
    topology::{brep::{p3::new_brep, p4::stitch_faces}, edge},
};
use solidcore_convert::brep::to_record;
use solidcore_ops::Body;
use solidcore_record::brep::{Frame, Surface as RecordSurface};

pub(crate) fn main() {
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let plate = create_box(&mut k, Point3::ZERO, 30., 20., 6.).unwrap();
    let tool = create_cylinder(&mut k, Point3::new(15., 10., -1.), 3., 8.).unwrap();
    let bore = boolean_difference(&mut k, plate, tool).unwrap();
    capture(&mut k, "bore", bore);

    let plane = |offset, start, end| Surface::from(Plane::new(
        Point3::new(offset, 0., 0.), Vec3::X, Vec3::Y, Vec2::new(1., 1.),
        &Extent2d::from_bounds(start, 0., end, 1.),
    ));
    for (name, surfaces) in [
        ("plane", vec![plane(0., 0., 1.), plane(0., 1., 2.), plane(0., 2., 3.)]),
        ("shifted-plane", vec![plane(0., 0., 1.), plane(1., 0., 1.)]),
    ] {
        let body = sheet(&mut k, &surfaces);
        capture(&mut k, name, body);
    }

    for name in ["cylinder", "swapped", "cone", "sphere", "torus"] {
        let mut surfaces = Vec::new();
        for (i, [start, end]) in [[15., 75.], [75., 135.]].into_iter().enumerate() {
            let domain = Extent2d::from_bounds(start, -20., end, 40.);
            let surface = match name {
                "cylinder" | "swapped" => {
                    let mut surface = Cone::new_cylinder_bounded(Point3::ZERO, Vec3::X, Vec3::Y,
                        3., start, end, 2., name == "swapped" && i == 1, false, false);
                    surface.make_nurb(&k).unwrap();
                    Surface::from(surface)
                }
                "cone" => {
                    let mut surface = Cone::new_bounded(Point3::ZERO, Vec3::X, Vec3::Y,
                        3., 2., start, end, 2., false, false, false);
                    surface.make_nurb(&k).unwrap();
                    Surface::from(surface)
                }
                "sphere" => Surface::from(Sphere::new(&k, Point3::ZERO, Vec3::X, Vec3::Y, domain, 3., Default::default()).unwrap()),
                "torus" => Surface::from(Torus::new(&k, Point3::ZERO, Vec3::X, Vec3::Y, domain, 8., 2., Default::default()).unwrap()),
                _ => unreachable!(),
            };
            surfaces.push(surface);
        }
        let body = sheet(&mut k, &surfaces);
        capture(&mut k, name, body);
    }
}

fn sheet(k: &mut Kernel, surfaces: &[Surface]) -> Brep {
    let mut body = new_brep(k, tol::USE_DEFAULT, tol::USE_DEFAULT).unwrap();
    for surface in surfaces {
        create_face_from_surface(k, &mut body, surface).unwrap();
    }
    stitch_faces(k, &mut body, 1.0e-6, None, false).unwrap();
    body.refresh_cached_topology();
    assert_eq!(body.face_list().len(), surfaces.len());
    body
}

fn capture(k: &mut Kernel, name: &str, mut body: Brep) {
    let (mut record, order) = to_record(k, &mut body).unwrap();
    let faces = order.record_faces();
    let mut shared = Vec::new();
    for (id, edge) in order.edges.iter().enumerate() {
        let incident = edge::faces(&body, *edge, None).unwrap();
        let [a, b] = incident.as_slice() else { continue };
        if a == b { continue; }
        let result = faces_continue(&body, *a, *b, *edge).unwrap();
        shared.push([id, faces[a] as usize, faces[b] as usize, usize::from(result == Continues::Proved)]);
    }
    assert!(!shared.is_empty(), "{name} has no shared edges");
    if matches!(name, "plane" | "cylinder" | "cone" | "sphere" | "torus") {
        assert!(shared.iter().all(|row| row[3] == 1), "{name}: {shared:?}");
    }
    if matches!(name, "shifted-plane" | "swapped") {
        assert!(shared.iter().all(|row| row[3] == 0), "{name}: {shared:?}");
    }
    // The exporter can emit a partial analytic patch as a free spline.
    // Retain the authored definition alongside that chart for the record replay.
    let frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let label = match name {
        "cylinder" | "swapped" => Some(RecordSurface::Cylinder { frame, radius: 3. }),
        "cone" => Some(RecordSurface::Cone { frame, radius_at_origin: 3., half_angle: (-0.5_f64).atan() }),
        "sphere" => Some(RecordSurface::Sphere { frame, radius: 3. }),
        "torus" => Some(RecordSurface::Torus { frame, major_radius: 8., minor_radius: 2., tube_start: 0. }),
        _ => None,
    };
    if let Some(label) = label {
        for face in &mut record.faces {
            if face.nurbs.is_none() {
                face.nurbs = Some(face.surface.clone());
            }
            face.surface = label.clone();
        }
    }
    println!("{name}\t{}", serde_json::to_string(&record).unwrap());
    print!("{name}-pairs");
    for row in &shared {
        for value in row { print!("\t{value}"); }
    }
    println!();

    if name == "plane" {
        assert!(faces_continue(&body, body.face_list()[0], body.face_list()[0], body.edge_list()[0]).is_err());
    }
    let ops = Body::from_kernel(body);
    let seed = shared[0][1];
    let keep = shared[0][0];
    for (key, seeds, barriers) in [
        ("grow", vec![seed], vec![]),
        ("keep", vec![seed], vec![keep]),
        ("picks", vec![shared[0][2], seed, shared[0][2]], vec![]),
    ] {
        let grown = ops.faces_on_one_surface(&order, &seeds, &barriers).unwrap();
        print!("{name}-{key}");
        for group in [seeds, barriers, grown] {
            print!("\t{}", group.len());
            for index in group { print!("\t{index}"); }
        }
        println!();
    }
    if name == "plane" {
        let [edge, first, second, _] = shared[0];
        assert!(ops.faces_on_one_surface(&order, &[record.faces.len()], &[]).is_err());
        assert!(ops.faces_on_one_surface(&order, &[first, second], &[record.edges.len()]).is_err(), "{edge}");
        println!("continuation-invalid\t1\t1\t1");
    }
}
