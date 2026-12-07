use std::collections::HashSet;
use solidcore_ops::pcurve::{TrimFace, Trims};
use solidcore_record::brep::Curve2;
use solidcore_step::{p21, topology::{Solid, named_face, read_faces_with, read_solid, read_solid_as_sheets, read_solid_without}, units};

struct PlanarOnly;

impl Trims for PlanarOnly {
    fn trims(&self, _: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        Err("expected exact planar trims".into())
    }
}

fn main() {
    let text = include_str!("../../Step/step_voids.stp").replace(
        "ENDSEC;\nEND-ISO-10303-21;",
        &format!("{}ENDSEC;\nEND-ISO-10303-21;", include_str!("../../Step/step_recovery_addendum.txt")),
    );
    let exchange = p21::parse(&text).unwrap();
    let context = units::Context::default();
    for (name, item, face) in [("cavity", 50, 1037), ("oriented", 9012, 9010), ("underlying", 9012, 1037),
        ("skip-unknown", 9015, 9013), ("unused-id", 50, 99)] {
        let shell = read_solid_without(&exchange, item, context, &PlanarOnly, &HashSet::from([face])).unwrap();
        observe(name, &shell);
    }
    for (name, item) in [("open-as-sheets", 9017), ("closed-as-sheets", 50)] {
        observe(name, &read_solid_as_sheets(&exchange, item, context, &PlanarOnly).unwrap());
    }
    println!("ordinary-refusals\t{}\t{}", u8::from(read_solid(&exchange, 9015, context).is_err()),
        u8::from(read_solid(&exchange, 9017, context).is_err()));
    let outer = [1037, 1058, 1073, 1085, 1097, 1106];
    let inner = [2037, 2058, 2073, 2085, 2097, 2106];
    for (name, excluded) in [("omit-outer-shell", HashSet::from(outer)),
        ("omit-all-faces", outer.into_iter().chain(inner).collect())] {
        match read_solid_without(&exchange, 50, context, &PlanarOnly, &excluded) {
            Ok(recovered) => observe(name, &recovered),
            Err(_) => println!("{name}\t-1"),
        }
    }

    for (name, item) in [("unknown-faces", 9015), ("oriented-faces", 9012)] {
        print!("{name}");
        for face in read_faces_with(&exchange, item, context, &PlanarOnly).unwrap() {
            match face.record {
                Ok(brep) => print!("\t{}\t1\t{}\t{}\t{}", face.face, brep.vertices.len(), brep.edges.len(), brep.faces.len()),
                Err(error) => {
                    assert_eq!(named_face(&error), Some(face.face));
                    print!("\t{}\t0\t0\t0\t0", face.face);
                }
            }
        }
        println!();
    }
    print!("diagnostics");
    for diagnostic in ["face #invalid; face #403", "face #18446744073709551616, face #09", "edge #8", "face #0"] {
        match named_face(diagnostic) {
            Some(id) => print!("\t1\t{id}"),
            None => print!("\t0\t0"),
        }
    }
    println!();
}

fn observe(label: &str, body: &Solid) {
    let brep = &body.brep;
    let voids = brep.regions.iter().filter(|r| r.void).count();
    let free = brep.edges.iter().filter(|edge| edge.uses.len() == 1).count();
    print!("{label}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
        u8::from(body.sheet), brep.vertices.len(), brep.edges.len(), brep.faces.len(), brep.shells.len(),
        brep.regions.len(), voids, free);
    for face in &body.face_origin {
        print!("\t{face}");
    }
    println!();
}
