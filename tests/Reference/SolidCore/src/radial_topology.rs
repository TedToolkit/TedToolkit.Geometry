use solidcore::{Kernel, math::Point3, primitive::api_primitives::create_box};
use solidcore_convert::brep::{to_kernel_body, to_record};
use solidcore_record::brep::{Loop, Shell, Surface};
use std::error::Error;

#[path = "joined_sheet_fixture.rs"]
mod joined_sheet_fixture;

pub fn run() -> Result<(), Box<dyn Error>> {
    let record = joined_sheet_fixture::joined_sheets(&[[1.0, 0.0], [0.0, -1.0], [0.0, 1.0]], &[0, 2, 1]);
    record.validate()?;
    let mut kernel = Kernel::default();
    let mut body = to_kernel_body(&mut kernel, &record, true)?;
    println!("radial\t{}\t{}\t{}", record.edges[0].uses[0].face, record.edges[0].uses[1].face, record.edges[0].uses[2].face);
    let refusal = to_record(&mut kernel, &mut body).err().ok_or("The native sheet export unexpectedly succeeded")?;
    if !refusal.to_string().contains("a sheet touching itself along an edge") {
        return Err(refusal.into());
    }
    println!("sheet-export-refused\t1");
    let mut closed = create_box(&mut kernel, Point3::new(0.0, 0.0, 0.0), 10.0, 10.0, 10.0)?;
    let (boxed, _) = to_record(&mut kernel, &mut closed)?;
    boxed.validate()?;
    let paired = boxed.edges.iter().filter(|edge| edge.uses.len() == 2 && edge.uses[0].upper != edge.uses[1].upper).count();
    println!("box\t{}\t{paired}", boxed.edges.len());

    let mut bad = record.clone();
    bad.edges[0].uses.pop();
    let missing = bad.validate().is_err();
    bad = record.clone();
    bad.edges[0].uses[2] = bad.edges[0].uses[1];
    let repeated = bad.validate().is_err();
    bad = record.clone();
    bad.edges[0].uses.swap(0, 1);
    let primary = bad.validate().is_err();
    bad = record.clone();
    bad.edges[0].uses[1].upper = true;
    let upper = bad.validate().is_err();
    println!("invalid\t{}\t{}\t{}\t{}", u8::from(missing), u8::from(repeated), u8::from(primary), u8::from(upper));

    // a_reversed_face_is_walked_backwards from solidcore-record/src/brep/tests.rs.
    let uvs = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let mut sheet = super::planar_sheet(
        Surface::Plane { origin: [0.0; 3], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0] },
        [[0.0, 1.0], [0.0, 1.0]], uvs, uvs.map(|[x, y]| [x, y, 0.0]));
    let Shell::Faces { faces, .. } = &mut sheet.shells[0] else { unreachable!() };
    faces[0].forward = false;
    let old_order = sheet.validate().is_err();
    sheet.edges.reverse();
    let visit_order = [3, 0, 2, 1];
    sheet.vertices = visit_order.map(|i| sheet.vertices[i].clone()).to_vec();
    let vertex_map = [1, 3, 2, 0];
    for edge in &mut sheet.edges {
        edge.vertices = edge.vertices.map(|i| vertex_map[i as usize]);
    }
    let Loop::Edges { edges } = &mut sheet.faces[0].loops[0] else { unreachable!() };
    for use_ in edges.iter_mut() {
        use_.edge = 3 - use_.edge;
    }
    let new_order = sheet.validate().is_ok();
    println!("backwards\t{}\t{}\t{}\t{}\t{}\t{}", u8::from(old_order), u8::from(new_order),
        sheet.edges[0].uses[0].position, sheet.edges[1].uses[0].position, sheet.edges[2].uses[0].position,
        sheet.edges[3].uses[0].position);
    Ok(())
}

