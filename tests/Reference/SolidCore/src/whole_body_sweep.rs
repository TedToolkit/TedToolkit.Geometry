use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::primitive::api_primitives::{create_box, create_cylinder, create_sphere};
use solidcore::primitive::primitive_creation::model::PrimitiveModel;
use solidcore::sweep::api_brep::{non_manifold_sweep, SweepSelection};
use solidcore::sweep::topology_sweep::access::SweepAccess;
use solidcore::sweep::trans_sweep_geometry::TranslationalSweepGeometry;
use solidcore::topology::{brep::p1, edge, vertex};
use solidcore::{Brep, Kernel, Point3, Vec3};
use solidcore_ops::Body;
use std::error::Error;

#[allow(dead_code)]
#[path = "trimmed_face_silhouettes.rs"]
mod spline_faces;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (name, direction, distance) in [
        ("box-axis", Vec3::Z, 4.0), ("box-negative", -Vec3::Y, 4.0),
        ("box-diagonal", Vec3::new(1.0, 2.0, 3.0), 4.0), ("box-grazing", Vec3::new(1.0, 1.0, 0.0), 4.0),
        ("cylinder-axis", Vec3::Z, 4.0), ("sphere-axis", Vec3::Z, 4.0),
        ("cylinder-axis-short", Vec3::Z, 4.0), ("cylinder-axis-tall", Vec3::Z, 4.0),
        ("cylinder-negative", -Vec3::Z, 4.0), ("sphere-negative", -Vec3::Z, 4.0),
        ("cylinder-oblique", Vec3::new(1.0, 2.0, 3.0), 4.0),
        ("cylinder-side", Vec3::X, 4.0),
        ("sphere-oblique", Vec3::new(1.0, 2.0, 3.0), 4.0),
        ("sphere-side", Vec3::X, 4.0),
    ] {
        let body = if name.starts_with("cylinder-") {
            let height = match name {
                "cylinder-axis-short" => 2.0,
                "cylinder-axis-tall" => 5.0,
                _ => 3.0,
            };
            create_cylinder(&mut k, Point3::ZERO, 1.5, height)?
        } else if name.starts_with("sphere-") {
            create_sphere(&mut k, Point3::ZERO, 1.5)?
        } else {
            create_box(&mut k, Point3::ZERO, 3.0, 7.0, 2.0)?
        };
        observe_silhouettes(&mut k, &body, name, direction)?;
        observe_sweep(&mut k, body, name, direction, distance)?;
    }
    observe_lower_dimensions(&mut k)?;
    observe_intersecting_sweeps(&mut k)?;
    observe_curved_merge(&mut k)?;
    observe_coincident_sheets(&mut k)?;
    observe_partially_coincident_sheets(&mut k)?;
    for (name, with_hole, remap) in [
        ("bowl-sheet", false, false),
        ("bowl-holed", true, false),
        ("bowl-remapped", false, true),
    ] {
        let (source, _, _, _) = spline_faces::bowl_in_chart(&mut k, [0.08, 0.08, 0.92, 0.92], with_hole, remap)?;
        let direction = Vec3::new(1.0, 2.0, 3.0);
        observe_silhouettes(&mut k, &source, name, direction)?;
        observe_sweep(&mut k, source, name, direction, 4.0)?;
    }
    Ok(())
}

fn observe_coincident_sheets(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::curve::curve::Curve;
    use solidcore::primitive::api_curves::create_circle;
    use solidcore::topology::brep::p5::create_wire_edge_from_curve;

    for (name, height, distance) in [
        ("merge-coincident-sphere", 0.0, 4.0),
        ("merge-coincident-sphere-negative", 0.0, -4.0),
        ("merge-coincident-cylinder", 1.0, 4.0),
        ("merge-coincident-cylinder-extension", 4.0, 4.0),
    ] {
        let mut source = if height == 0.0 {
            create_sphere(k, Point3::ZERO, 1.5)?
        } else {
            create_cylinder(k, Point3::ZERO, 1.5, 3.0)?
        };
        let profile = Curve::from(create_circle(Point3::new(0.0, 0.0, height), 1.5)?);
        let range = profile.natural_interval();
        create_wire_edge_from_curve(k, &mut source, profile, range)?;
        observe_sweep(k, source, name, Vec3::Z, distance)?;
    }
    Ok(())
}

fn observe_curved_merge(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::curve::curve::Curve;
    use solidcore::primitive::api_curves::{create_circle, create_line_segment};
    use solidcore::primitive::api_trim_ops::create_planar_faces;
    use solidcore::topology::brep::p5::create_wire_edge_from_curve;
    for name in ["merge-sphere-offset", "merge-sphere-seam", "merge-sphere-cap", "merge-sphere-outside",
        "merge-cylinder-sheet"] {
        let (mut source, profile) = if name == "merge-cylinder-sheet" {
            let points = [Point3::ZERO, Vec3::X * 3.0, Point3::new(3.0, 7.0, 0.0), Vec3::Y * 7.0];
            let edges = (0..4).map(|i| create_line_segment(points[i], points[(i + 1) % 4]).map(Curve::from))
                .collect::<solidcore::Result<Vec<_>>>()?;
            (create_planar_faces(k, &edges)?, Curve::from(create_circle(Point3::new(1.5, 3.5, 0.0), 2.0)?))
        } else {
            let (x0, x1, y, z) = match name {
                "merge-sphere-seam" => (-2.0, 2.0, 0.0, 0.0),
                "merge-sphere-cap" => (-2.0, 2.0, 0.5, -0.75),
                "merge-sphere-outside" => (1.30, 2.0, 1.32, 0.0),
                _ => (-2.0, 2.0, 0.5, 0.0),
            };
            (create_sphere(k, Point3::ZERO, 1.5)?,
                Curve::from(create_line_segment(Point3::new(x0, y, z), Point3::new(x1, y, z))?))
        };
        let range = profile.natural_interval();
        create_wire_edge_from_curve(k, &mut source, profile, range)?;
        observe_sweep(k, source, name, Vec3::Z, 4.0)?;
    }
    Ok(())
}

fn observe_partially_coincident_sheets(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::curve::curve::Curve;
    use solidcore::primitive::api_curves::{create_arc, create_circle};
    use solidcore::topology::brep::p5::create_wire_edge_from_curve;

    for (name, height, distance, closed) in [
        ("merge-partial-sphere-circle", -0.5, 4.0, true),
        ("merge-partial-sphere-arc", -0.5, 4.0, false),
        ("merge-partial-sphere-negative", 0.5, -4.0, false),
        ("merge-partial-sphere-forward-refusal", 0.5, 4.0, false),
        ("merge-coincident-sphere-arc", 0.0, 4.0, false),
        ("merge-touch-sphere-arc", 4.0, 4.0, false),
    ] {
        let mut source = create_sphere(k, Point3::ZERO, 1.5)?;
        let center = Point3::new(0.0, 0.0, height);
        let profile = Curve::from(if closed { create_circle(center, 1.5)? } else { create_arc(center, 1.5, 10.0, 100.0)? });
        let range = profile.natural_interval();
        create_wire_edge_from_curve(k, &mut source, profile, range)?;
        observe_sweep(k, source, name, Vec3::Z, distance)?;
    }
    Ok(())
}

fn observe_intersecting_sweeps(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::curve::curve::Curve;
    use solidcore::primitive::api_curves::create_line_segment;
    use solidcore::primitive::api_trim_ops::create_planar_faces;
    use solidcore::topology::brep::{p2::ArenaNotifyState, p5::create_wire_edge_from_curve, p9::make_shell_vertex};

    for name in [
        "intersect-contact", "intersect-partial", "intersect-inside", "intersect-through",
        "intersect-attached", "intersect-rail-through", "intersect-rail-inside", "intersect-rail-boundary",
        "intersect-box-through",
        "intersect-rail-sphere-pole", "intersect-rail-sphere-off-axis",
    ] {
        let mut body = if name == "intersect-box-through" {
            create_box(k, Point3::ZERO, 3.0, 7.0, 2.0)?
        } else if name.starts_with("intersect-rail-sphere") {
            create_sphere(k, Point3::ZERO, 1.5)?
        } else {
            let points = [Point3::ZERO, Vec3::X * 3.0, Point3::new(3.0, 7.0, 0.0), Vec3::Y * 7.0];
            let edges = (0..4).map(|i| create_line_segment(points[i], points[(i + 1) % 4]).map(Curve::from))
                .collect::<solidcore::Result<Vec<_>>>()?;
            create_planar_faces(k, &edges)?
        };
        if name.starts_with("intersect-rail") {
            let point = match name {
                "intersect-rail-through" => Point3::new(1.0, 3.0, -1.0),
                "intersect-rail-inside" => Point3::new(1.0, 3.0, 0.0),
                "intersect-rail-sphere-pole" => Point3::new(0.0, 0.0, -3.0),
                "intersect-rail-sphere-off-axis" => Point3::new(0.75, 0.5, -3.0),
                _ => Point3::new(0.0, 3.0, 0.0),
            };
            let mut state = ArenaNotifyState::new(&body);
            make_shell_vertex(&mut body, None, point, &mut state.env(None))?;
        } else {
            let (a, b) = match name {
                "intersect-contact" => (Point3::ZERO, Vec3::X * 3.0),
                "intersect-partial" => (Point3::new(-1.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)),
                "intersect-inside" => (Point3::new(1.0, 3.0, 0.0), Point3::new(2.0, 3.0, 0.0)),
                "intersect-attached" => (Point3::new(-1.0, 3.0, 0.0), Point3::new(0.0, 3.0, 0.0)),
                _ => (Point3::new(-1.0, 3.0, 0.0), Point3::new(4.0, 3.0, 0.0)),
            };
            let curve = Curve::from(create_line_segment(a, b)?);
            let range = curve.natural_interval();
            create_wire_edge_from_curve(k, &mut body, curve, range)?;
        }
        observe_sweep(k, body, name, Vec3::Z, 4.0)?;
    }
    Ok(())
}

fn observe_lower_dimensions(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    use solidcore::curve::curve::Curve;
    use solidcore::geom::tol::USE_DEFAULT;
    use solidcore::primitive::api_curves::create_line_segment;
    use solidcore::primitive::api_trim_ops::create_planar_faces;
    use solidcore::topology::brep::{p2::ArenaNotifyState, p3::new_brep, p5::create_wire_edge_from_curve,
        p9::make_shell_vertex};

    for name in ["free-edge", "parallel-edge", "isolated-point", "mixed-box-wire", "planar-sheet"] {
        let mut body = if name == "mixed-box-wire" {
            create_box(k, Point3::ZERO, 3.0, 7.0, 2.0)?
        } else if name == "planar-sheet" {
            let corners = [Point3::ZERO, Vec3::X * 3.0, Point3::new(3.0, 7.0, 0.0), Vec3::Y * 7.0];
            let edges = (0..4).map(|i| create_line_segment(corners[i], corners[(i + 1) % 4]).map(Curve::from))
                .collect::<solidcore::Result<Vec<_>>>()?;
            create_planar_faces(k, &edges)?
        } else {
            new_brep(k, USE_DEFAULT, USE_DEFAULT)?
        };
        if matches!(name, "free-edge" | "parallel-edge" | "mixed-box-wire") {
            let first = Point3::new(12.0, 15.0, 0.0);
            let last = if name == "parallel-edge" { first + Vec3::Z * 2.0 } else { first + Vec3::X * 3.0 };
            let curve = Curve::from(create_line_segment(first, last)?);
            let range = curve.natural_interval();
            create_wire_edge_from_curve(k, &mut body, curve, range)?;
        } else if name == "isolated-point" {
            let mut state = ArenaNotifyState::new(&body);
            make_shell_vertex(&mut body, None, Point3::new(12.0, 8.0, 1.0), &mut state.env(None))?;
        }
        observe_sweep(k, body, name, Vec3::Z, 4.0)?;
    }
    Ok(())
}

fn observe_silhouettes(k: &mut Kernel, source: &Brep, name: &str, direction: Vec3) -> Result<(), Box<dyn Error>> {
    let mut model = PrimitiveModel::new(k, source.clone_standing_for_self()?);
    let motion = TranslationalSweepGeometry::new(direction);
    let start = motion.start_coord_system(Point3::ZERO)?;
    let frame = Axis2Placement::new(Point3::ZERO, start.x_axis(), start.y_axis());
    let scene = match model.hcr(PrimitiveModel::MAIN, frame.invert(), 0.001, 5.0_f64.to_radians(), false, false, true) {
        Ok(scene) => scene,
        Err(_) => {
            println!("{name}-silhouettes\t0");
            return Ok(());
        }
    };
    let ids = model.silhouette_edges(scene.brep)?;
    let b = model.brep(scene.brep)?;
    let k = model.kernel(scene.brep)?;
    print!("{name}-silhouettes\t1\t{}\t{}", ids.len(), p1::faces(b, None)?.len());
    let mut middle = Vec::new();
    for id in ids {
        let curve = edge::curve(b, id)?.ok_or("missing silhouette curve")?;
        let t = edge::interval(b, id)?.mid();
        middle.push(frame.transform_point(curve.evaluate_point(k, t)?));
    }
    points(&mut middle);
    println!();
    Ok(())
}

fn observe_sweep(k: &mut Kernel, mut b: Brep, name: &str, direction: Vec3, distance: f64) -> Result<(), Box<dyn Error>> {
    if non_manifold_sweep(k, &mut b, None, direction, distance, true, false, SweepSelection::default()).is_err() {
        println!("{name}-result\t0");
        println!("{name}-record\t0\t0\t0");
        return Ok(());
    }
    let faces = p1::faces(&b, None)?;
    let edges = p1::edges(&b, None)?;
    let vertex_ids = p1::vertices(&b, None)?;
    let mut vertices = vertex_ids.iter().map(|&id| vertex::point(&b, id)).collect::<solidcore::Result<Vec<_>>>()?;
    let mut copy = b.clone_standing_for_self()?;
    if name == "intersect-box-through" {
        let zone = copy.tolerance() / 4.0;
        let mut degenerate = 0;
        for &face in &faces {
            degenerate += usize::from(
                solidcore::topology::face::p3::is_degenerate(k, &mut copy, face, false, Some(zone))?,
            );
        }
        print!("{name}-boundary\t{degenerate}\t{}", edges.len());
        for &id in &edges {
            let first = edge::vertex(&b, id)?.ok_or("missing edge endpoint")?;
            let last = edge::other_vertex(&b, id, Some(first))?.ok_or("missing other endpoint")?;
            let a = vertex::point(&b, first)?;
            let z = vertex::point(&b, last)?;
            print!("\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}\t{:.17}", a.x, a.y, a.z, z.x, z.y, z.z);
        }
        println!();
        copy = b.clone_standing_for_self()?;
    }
    let portable = solidcore_convert::brep::to_record(k, &mut copy)
        .is_ok_and(|(record, _)| record.validate().is_ok());
    println!("{name}-record\t{}\t{}\t{}", u8::from(portable), b.regions().ids().count(), b.shells().ids().count());
    let body = Body::from_kernel(b);
    print!("{name}-result\t1\t{}\t{}\t{}\t{:.17}\t{:.17}",
        faces.len(), edges.len(), vertices.len(), body.area(1e-8).unwrap_or(-1.0), body.volume(1e-8).unwrap_or(-1.0));
    points(&mut vertices);
    println!();
    Ok(())
}

fn points(points: &mut [Point3]) {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z)));
    for p in points {
        print!("\t{:.17}\t{:.17}\t{:.17}", p.x, p.y, p.z);
    }
}
