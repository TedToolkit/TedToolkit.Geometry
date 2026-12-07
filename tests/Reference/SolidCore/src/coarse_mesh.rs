use solidcore::primitive::api_primitives::create_box;
use solidcore::{Kernel, Point3};
use solidcore_convert::brep::to_record;
use solidcore_tess::{Mesh, plan, preview};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    print!("coarse-tolerance");
    for (size, detail) in [(100.0, 0), (100.0, 1), (100.0, 2), (100.0, 8), (100.0, 9), (0.001, 8)] {
        let rule = preview::tolerance(size, detail);
        print!("\t{:.17}\t{:.17}", rule.chord, rule.angle.ok_or("coarse turn rule")?);
    }
    println!();

    let mut k = Kernel::default();
    let mut body = create_box(&mut k, Point3::ZERO, 3.0, 4.0, 12.0)?;
    let (record, _) = to_record(&mut k, &mut body)?;
    for (key, initial, count) in [("coarse-preflight", 5, 1), ("coarse-over", 11, 1),
        ("coarse-exact", 12, 1), ("coarse-sequence", 32, 3)] {
        let mut remaining = initial;
        print!("{key}");
        for _ in 0..count {
            let mut returned = 0;
            let mut success = false;
            if preview::admit(record.faces.len(), remaining).is_ok() {
                let (plan, stats) = plan(&record, &preview::tolerance(13.0, 1), 13.0)?;
                let (mesh, refused) = plan.evaluate();
                if !stats.unmeshed.is_empty() || !refused.is_empty() {
                    return Err("expected a mesh of the complete box".into());
                }
                success = preview::charge(&mesh, &mut remaining).is_ok();
                if success {
                    returned = mesh.triangles.len();
                }
            }
            print!("\t{}\t{remaining}\t{returned}", u8::from(success));
        }
        println!();
    }

    let invalid = Mesh { positions: vec![[0.0, f64::NAN, 0.0].into()], ..Mesh::default() };
    let mut remaining = 10;
    println!("coarse-nonfinite\t{}\t{remaining}", u8::from(preview::charge(&invalid, &mut remaining).is_ok()));
    Ok(())
}
