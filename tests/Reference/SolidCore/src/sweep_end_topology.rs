use solidcore::curve::curve::Curve;
use solidcore::primitive::api_curves::{create_circle, create_line_segment};
use solidcore::primitive::api_primitives::create_box;
use solidcore::primitive::api_trim_ops::create_planar_faces;
use solidcore::primitive::primitive_creation::model::PrimitiveModel;
use solidcore::sweep::api_brep::{create_linear_sweep_with_repetitions, create_rotational_sweep_with_repetitions};
use solidcore::sweep::rotational_sweep_geometry::RotationalSweepGeometry;
use solidcore::sweep::topology_sweep::access::SweepAccess;
use solidcore::sweep::topology_sweep::engine::{check_sweep_repetitions, SweepTargets};
use solidcore::sweep::topology_sweep::geometry::SweepGeometry;
use solidcore::sweep::topology_sweep::{SweepEntity, TopologySweep, TopologySweepOptions};
use solidcore::sweep::trans_sweep_geometry::TranslationalSweepGeometry;
use solidcore::topology::{brep::p1, edge, face, vertex, EdgeId};
use solidcore::{Brep, Kernel, Point3, Vec3};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let rectangle = rectangle()?;
    let ring = [
        Curve::from(create_circle(Vec3::X * 5.0, 2.0)?),
        Curve::from(create_circle(Vec3::X * 5.0, 1.0)?),
    ];
    for name in [
        "translate-vertex", "translate-edge", "translate-face", "translate-adjacent", "rotate-edge", "rotate-hole", "rotate-full-edge",
        "rotate-full-face", "rotate-fixed-vertex",
    ] {
        let profile: &[Curve] = if name == "rotate-hole" { &ring } else { &rectangle };
        let mut source = if name == "translate-adjacent" {
            create_box(&mut kernel, Point3::new(2.0, 1.0, 0.0), 3.0, 2.0, 2.0)?
        } else {
            create_planar_faces(&mut kernel, profile)?
        };
        let main = PrimitiveModel::MAIN;
        let face = p1::faces(&source, None)?[0];
        let mut targets = SweepTargets::default();
        if name.ends_with("face") || name == "rotate-hole" {
            targets.faces_same = Some(vec![Some((main, face))]);
        }
        if name == "translate-adjacent" {
            let mut top = None;
            let mut side = None;
            for face in p1::faces(&source, None)? {
                let ids = face::p4::vertices(&source, face, None, false, None)?;
                let points = ids.into_iter().map(|id| vertex::point(&source, id)).collect::<solidcore::Result<Vec<_>>>()?;
                if points.iter().all(|p| (p.z - 2.0).abs() < 1e-10) {
                    top = Some((main, face));
                }
                if points.iter().all(|p| (p.y - 1.0).abs() < 1e-10) {
                    side = Some((main, face));
                }
            }
            targets.faces_same = Some(vec![Some(top.ok_or("expected top face")?), Some(side.ok_or("expected side face")?)]);
        }
        if name.ends_with("edge") || name == "translate-face" {
            let edge = p1::edges(&source, None)?.into_iter().find(|id| {
                edge_point(&kernel, &source, *id).is_ok_and(|p| p.distance(Point3::new(2.0, 2.0, 0.0)) < 1e-8)
            }).ok_or("expected left profile edge")?;
            targets.edges_same = Some(vec![Some((main, edge))]);
        }
        if name.ends_with("vertex") || name == "translate-face" {
            let vertex = p1::vertices(&source, None)?.into_iter().find(|id| {
                vertex::point(&source, *id).is_ok_and(|p| p.distance(Point3::new(2.0, 1.0, 0.0)) < 1e-8)
            }).ok_or("expected first profile vertex")?;
            if name == "rotate-fixed-vertex" {
                source.vertex_mut(vertex)?.tolerance = 1e-3;
            }
            targets.vertices_same = Some(vec![Some((main, vertex))]);
        }
        let geometry = if name.starts_with("translate") {
            SweepGeometry::Translation(TranslationalSweepGeometry::new(Vec3::Z * 4.0))
        } else {
            let (center, axis, angle) = match name {
                "rotate-fixed-vertex" => (Point3::new(2.0, 1.0, 0.0), Vec3::Z, 75.0),
                "rotate-full-edge" | "rotate-full-face" => (Point3::ZERO, Vec3::Z, 360.0),
                _ => (Point3::new(1.0, -2.0, 0.0), -Vec3::Z, 75.0),
            };
            SweepGeometry::Rotation(RotationalSweepGeometry::new(center, axis, angle, 1e-5))
        };
        let mut model = PrimitiveModel::new(&mut kernel, source);
        let destination = model.add_brep(Brep::new_with_infinite_region()?)?;
        let region = model.infinite_region(destination)?;
        let mut sweep = TopologySweep::new(TopologySweepOptions { stitching: false, ..TopologySweepOptions::default() });
        if sweep.do_sweep(&mut model, &geometry, Some(main), Some((destination, region)), &mut targets).is_err() {
            println!("{name}\t0");
            continue;
        }
        let swept = model.brep(destination)?;
        let k = model.kernel(destination)?;
        let vertices = p1::vertices(swept, None)?;
        let edges = p1::edges(swept, None)?;
        let faces = p1::faces(swept, None)?;
        let mut vertices_to_same = 0;
        let mut edges_to_same = 0;
        let mut faces_to_same = 0;
        let mut reverse = 0;
        for (source, image) in &sweep.to_same {
            match image {
                Some(SweepEntity::Vertex(owner, id)) if *owner == destination && swept.vertex(*id).is_ok() => vertices_to_same += 1,
                Some(SweepEntity::Edge(owner, id)) if *owner == destination && swept.edge(*id).is_ok() => edges_to_same += 1,
                Some(SweepEntity::Face(owner, id)) if *owner == destination && swept.face(*id).is_ok() => faces_to_same += 1,
                _ => continue,
            }
            reverse += usize::from(sweep.get_from_same(*image) == *source);
        }
        print!("{name}\t1\t{}\t{}\t{}\t{vertices_to_same}\t{edges_to_same}\t{faces_to_same}\t{reverse}",
            vertices.len(), edges.len(), faces.len());
        let mut points = vertices.iter().map(|id| vertex::point(swept, *id)).collect::<solidcore::Result<Vec<_>>>()?;
        let mut middles = edges.iter().map(|id| edge_point(k, swept, *id)).collect::<solidcore::Result<Vec<_>>>()?;
        emit_points(&mut points);
        emit_points(&mut middles);
        println!();
    }
    println!("budget-at-limit\t{}", i32::from(check_sweep_repetitions(4096).is_ok()));
    println!("budget-over-limit\t{}", i32::from(check_sweep_repetitions(4097).is_ok()));
    let profile: Vec<_> = rectangle.iter().map(Some).collect();
    emit_budget("budget-linear-over",
        create_linear_sweep_with_repetitions(&mut kernel, &profile, Vec3::Z, 1.0, 4097, true))?;
    emit_budget("budget-linear-stationary",
        create_linear_sweep_with_repetitions(&mut kernel, &profile, Vec3::Z, 0.0, 4097, true))?;
    let line = Curve::from(create_line_segment(Vec3::X * 2.0, Vec3::X * 2.0 + Vec3::Z)?);
    emit_budget("budget-rotation-over",
        create_rotational_sweep_with_repetitions(&mut kernel, &[Some(&line)], Point3::ZERO, Vec3::Z, 0.01, 4097, false))?;
    emit_budget("budget-rotation-full",
        create_rotational_sweep_with_repetitions(&mut kernel, &[Some(&line)], Point3::ZERO, Vec3::Z, 360.0, 4097, false))
}

fn rectangle() -> solidcore::Result<Vec<Curve>> {
    let points = [
        Point3::new(2.0, 1.0, 0.0), Point3::new(5.0, 1.0, 0.0),
        Point3::new(5.0, 3.0, 0.0), Point3::new(2.0, 3.0, 0.0),
    ];
    (0..4).map(|i| create_line_segment(points[i], points[(i + 1) % 4]).map(Curve::from)).collect()
}

fn edge_point(kernel: &Kernel, brep: &Brep, id: EdgeId) -> solidcore::Result<Point3> {
    let curve = edge::curve(brep, id)?.expect("the fixture edges have curves");
    curve.evaluate_point(kernel, edge::interval(brep, id)?.evaluate(0.5))
}

fn emit_points(points: &mut [Point3]) {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z)));
    for p in points {
        print!("\t{:.17}\t{:.17}\t{:.17}", p.x, p.y, p.z);
    }
}

fn emit_budget(name: &str, result: solidcore::Result<Brep>) -> Result<(), Box<dyn Error>> {
    match result {
        Ok(brep) => println!("{name}\t1\t{}", p1::faces(&brep, None)?.len()),
        Err(_) => println!("{name}\t0"),
    }
    Ok(())
}
