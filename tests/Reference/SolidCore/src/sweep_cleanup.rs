use solidcore::curve::curve::Curve;
use solidcore::primitive::api_curves::{create_circle, create_line_segment};
use solidcore::primitive::api_primitives::create_sphere;
use solidcore::primitive::api_trim_ops::{create_planar_faces, trim_project_parallel, TrimObject};
use solidcore::primitive::primitive_creation::model::PrimitiveModel;
use solidcore::sweep::topology_sweep::access::SweepAccess;
use solidcore::topology::{brep::{p4, p10::TrimType}, edge, edgeuse::p1 as edgeuse, face, loopuse};
use solidcore::{Brep, Kernel, Point3, Vec3};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    for (name, length, width, tolerance, split) in [
        ("ordinary-face", 10.0, 1.0, 0.02, false),
        ("thin-face-small-zone", 10.0, 0.01, 0.001, false),
        ("thin-face-large-zone", 10.0, 0.01, 0.02, false),
        ("thin-face-split-edge", 10.0, 0.01, 0.02, true),
        ("point-sized-face", 0.01, 0.01, 0.02, false),
    ] {
        let mut body = create_planar_faces(&mut kernel, &profile(length, width, split)?)?;
        emit_degeneracy(&kernel, &mut body, name, tolerance)?;
    }
    let mut sphere = create_sphere(&mut kernel, Point3::ZERO, 2.0)?;
    emit_degeneracy(&kernel, &mut sphere, "sphere-face", 1e-5)?;

    let square = profile(1.0, 1.0, false)?;
    for (name, y0, y1) in [("detached-slit", 0.25, 0.75), ("anchored-slit", -1.0, 0.5)] {
        let sheet = create_planar_faces(&mut kernel, &square)?;
        let cut = Curve::from(create_line_segment(Point3::new(0.5, y0, 1.0), Point3::new(0.5, y1, 1.0))?);
        let body = trim_project_parallel(&mut kernel, TrimObject::Brep(Box::new(sheet)), &cut, Vec3::Z,
            Point3::new(0.25, 0.5, 0.0), TrimType::Split)?;
        emit_slits(&mut kernel, body, name)?;
    }
    let mut with_hole = square;
    with_hole.push(Curve::from(create_circle(Point3::new(0.5, 0.5, 0.0), 0.2)?));
    let body = create_planar_faces(&mut kernel, &with_hole)?;
    emit_slits(&mut kernel, body, "ordinary-hole")
}

fn profile(length: f64, width: f64, split: bool) -> solidcore::Result<Vec<Curve>> {
    let mut corners = vec![Point3::ZERO];
    if split {
        corners.push(Vec3::X * (length * 0.4));
    }
    corners.extend([Vec3::X * length, Point3::new(length, width, 0.0), Vec3::Y * width]);
    (0..corners.len()).map(|i| create_line_segment(corners[i], corners[(i + 1) % corners.len()]).map(Curve::from)).collect()
}

fn emit_degeneracy(kernel: &Kernel, body: &mut Brep, name: &str, tolerance: f64) -> Result<(), Box<dyn Error>> {
    let id = body.faces().ids().next().ok_or("expected one face")?;
    let boundary = face::p3::is_degenerate(kernel, body, id, true, Some(tolerance))?;
    let with_probe = face::p3::is_degenerate(kernel, body, id, false, Some(tolerance))?;
    println!("{name}\t{}\t{}", i32::from(boundary), i32::from(with_probe));
    Ok(())
}

fn topology_counts(body: &Brep) -> solidcore::Result<[usize; 4]> {
    let mut loops = 0;
    for id in body.faces().ids() {
        loops += face::p2::loops(body, id, false, None)?.len();
    }
    Ok([body.faces().ids().count(), body.edges().ids().count(), body.vertices().ids().count(), loops])
}

// Exercise the same isolated-inner-loop test and Euler deletion as topology_sweep/regularize.rs.
fn emit_slits(kernel: &mut Kernel, body: Brep, name: &str) -> Result<(), Box<dyn Error>> {
    let before = topology_counts(&body)?;
    let mut model = PrimitiveModel::new(kernel, body);
    model.with_brep_mut(PrimitiveModel::MAIN, |k, b, _, env| {
        b.set_editing_enabled(true);
        let mut slits = std::collections::BTreeSet::new();
        for id in b.faces().ids() {
            for inner in face::p2::loops(b, id, false, None)?.into_iter().skip(1) {
                let uses = loopuse::loop_edgeuses(b, inner)?;
                if let [a, c] = uses.as_slice() {
                    if let Some(e) = edgeuse::edge(b, *a)? {
                        if edgeuse::edge(b, *c)? == Some(e) && edgeuse::orientation(b, *a)? != edgeuse::orientation(b, *c)?
                            && !edge::is_closed(b, e)? && b.edge(e)?.edgeuses.len() == 4
                            && edge::faces(b, e, None)?.iter().all(|&f| f == id)
                        {
                            slits.insert(e);
                        }
                    }
                }
            }
        }
        for slit in slits {
            p4::delete_edge(k, b, &mut p4::DeleteEnv::from_notify(env), slit, None)?;
        }
        Ok(())
    })?;
    let body = model.into_brep()?;
    print!("{name}");
    for count in before.into_iter().chain(topology_counts(&body)?) {
        print!("\t{count}");
    }
    println!();
    Ok(())
}
