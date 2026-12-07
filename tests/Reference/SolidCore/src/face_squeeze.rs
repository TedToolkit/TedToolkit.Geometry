use solidcore::curve::curve::Curve;
use solidcore::curve::{arc::ArcDefinition, ellipse::Ellipse};
use solidcore::primitive::{api_curves::create_line_segment, api_primitives::create_box, api_trim_ops::create_planar_faces};
use solidcore::topology::{brep::{p1, p5::{squeeze_face, SqueezedFace}}, edge, face, vertex, FaceId};
use solidcore::{Brep, Kernel, Point3, Vec3};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    for (name, width, split) in [
        ("isolated-thin", 0.01, false), ("isolated-split", 0.01, true), ("isolated-wide", 1.0, false),
    ] {
        let mut corners = vec![Point3::ZERO];
        if split {
            corners.push(Vec3::X * 1.5);
        }
        corners.extend([Vec3::X * 4.0, Point3::new(4.0, width, 0.0), Vec3::Y * width]);
        let profile = (0..corners.len()).map(|i| {
            create_line_segment(corners[i], corners[(i + 1) % corners.len()]).map(Curve::from)
        }).collect::<solidcore::Result<Vec<_>>>()?;
        let body = create_planar_faces(&mut kernel, &profile)?;
        let face = p1::faces(&body, None)?[0];
        emit(&mut kernel, body, face, name)?;
    }
    for (name, width) in [("thin-box-base", 0.01), ("ordinary-box-base", 1.0)] {
        let body = create_box(&mut kernel, Point3::ZERO, 4.0, width, 2.0)?;
        let face = p1::faces(&body, None)?.into_iter().find(|id| {
            face::p4::vertices(&body, *id, None, false, None).is_ok_and(|ids|
                !ids.is_empty() && ids.into_iter().all(|v| vertex::point(&body, v).is_ok_and(|p| p.z == 0.0)))
        }).ok_or("expected box base")?;
        emit(&mut kernel, body, face, name)?;
    }
    let mut arcs = Vec::new();
    for start in [0.0, std::f64::consts::PI] {
        arcs.push(Curve::from(Ellipse::arc(&kernel, &ArcDefinition {
            centre: Point3::ZERO, axis: Vec3::Z, reference: Vec3::X, radius: 0.01,
            start, end: start + std::f64::consts::PI,
        })?));
    }
    let mut body = create_planar_faces(&mut kernel, &arcs)?;
    let (record, _) = solidcore_convert::brep::to_record(&mut kernel, &mut body)?;
    println!("two-short-arcs-input\t{}", serde_json::to_string(&record)?);
    let face = p1::faces(&body, None)?[0];
    emit(&mut kernel, body, face, "two-short-arcs")?;
    regularize_selected(&mut kernel)
}

fn regularize_selected(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    let mut profile = Vec::new();
    for (i, width) in [0.01, 0.01, 0.01, 1.0].into_iter().enumerate() {
        let start = Vec3::X * (i as f64 * 6.0);
        let corners = [start, start + Vec3::X * 4.0, start + Point3::new(4.0, width, 0.0), start + Vec3::Y * width];
        for j in 0..4 {
            profile.push(Curve::from(create_line_segment(corners[j], corners[(j + 1) % 4])?));
        }
    }
    let mut body = create_planar_faces(k, &profile)?;
    body.set_editing_enabled(true);
    body.set_tolerance(0.05);
    let mut removed = 0;
    for id in p1::faces(&body, None)? {
        let selected = face::p4::vertices(&body, id, None, false, None)?.into_iter().all(|v| {
            vertex::point(&body, v).is_ok_and(|p| p.x < 5.0 || p.x > 11.0)
        });
        if selected && face::p3::is_degenerate(k, &mut body, id, true, Some(0.0125))? {
            squeeze_face(k, &mut body, true, id, Some(0.05), &mut SqueezedFace::default())?;
            removed += 1;
        }
    }
    let vertices = p1::vertices(&body, None)?;
    let edges = p1::edges(&body, None)?;
    let wires = edges.iter().filter(|&&id| edge::faces(&body, id, None).is_ok_and(|faces| faces.is_empty())).count();
    println!("regularized-selected\t{removed}\t{}\t{}\t{}\t{wires}", p1::faces(&body, None)?.len(), edges.len(), vertices.len());
    Ok(())
}

fn emit(k: &mut Kernel, mut body: Brep, face: FaceId, name: &str) -> Result<(), Box<dyn Error>> {
    body.set_editing_enabled(true);
    let mut output = SqueezedFace::default();
    let status = squeeze_face(k, &mut body, true, face, Some(0.05), &mut output);
    let vertices = p1::vertices(&body, None)?;
    let edges = p1::edges(&body, None)?;
    let wire_count = edges.iter().filter(|&&id| edge::faces(&body, id, None).is_ok_and(|faces| faces.is_empty())).count();
    print!("{name}\t{}\t{}\t{}\t{}\t{wire_count}\t{}\t{}\t{}",
        i32::from(status.is_ok()), p1::faces(&body, None)?.len(), edges.len(), vertices.len(),
        output.deleted_vertices.len(), output.deleted_edges.len(), output.new_edges.len());
    let mut points = vertices.into_iter().map(|id| vertex::point(&body, id)).collect::<solidcore::Result<Vec<_>>>()?;
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)).then(a.z.total_cmp(&b.z)));
    for p in points {
        print!("\t{:.17}\t{:.17}\t{:.17}", p.x, p.y, p.z);
    }
    println!();
    Ok(())
}
