//! Replays solidcore-convert/tests/order_pieces.rs and a same-shell contact.

use solidcore::{
    Brep as KernelBrep, Kernel, Vec3, boolean::api_brep::boolean_union, primitive::api_primitives::create_box,
};
use solidcore_convert::brep::{Order, to_kernel, to_record};
use solidcore_record::brep::{Brep, Loop, Region, Shell};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let one = create_box(&mut k, Vec3::ZERO, 2., 2., 2.)?;
    capture(&mut k, "box", one)?;
    let mut touching = None;
    for (name, offset) in [("edge", [2., 2., 0.]), ("point", [2., 2., 2.]), ("apart", [4., 3., 4.])] {
        let left = create_box(&mut k, Vec3::ZERO, 2., 2., 2.)?;
        let right = create_box(&mut k, Vec3::new(offset[0], offset[1], offset[2]), 2., 2., 2.)?;
        let union = boolean_union(&mut k, left, right)?;
        let record = capture(&mut k, name, union)?;
        if name == "edge" {
            touching = Some(record);
        }
    }
    let contact = one_shell(touching.expect("touching boxes"))?;
    println!("same-shell-source\t{}", serde_json::to_string(&contact)?);
    let (body, _) = to_kernel(&mut k, &contact, true)?;
    capture(&mut k, "same-shell", body)?;
    Ok(())
}

fn capture(k: &mut Kernel, name: &str, mut body: KernelBrep) -> Result<Brep, Box<dyn std::error::Error>> {
    let (record, order) = to_record(k, &mut body)?;
    let pieces = order.pieces(&record)?;
    if name == "edge" || name == "same-shell" {
        assert_eq!(pieces.len(), 2);
        assert_eq!(pieces[0].kernel, pieces[1].kernel);
        assert_ne!(pieces[0].edge, pieces[1].edge);
    }
    for (i, &f) in order.faces.iter().enumerate() {
        assert_eq!(order.record_faces()[&f] as usize, i);
    }
    for (i, &e) in order.edges.iter().enumerate() {
        assert!(order.record_edges()[&e] as usize <= i);
    }
    for (i, &v) in order.vertices.iter().enumerate() {
        assert!(order.record_vertices()[&v] as usize <= i);
    }
    print!("{name}\t{}\t{}\t{}\t{}\t{}\t{}\t{}", record.faces.len(), record.edges.len(),
        record.vertices.len(), order.record_faces().len(), order.record_edges().len(), order.record_vertices().len(), pieces.len());
    let mut sides: Vec<_> = pieces.iter().map(|piece| {
        let faces = &piece.faces;
        let mut sums: Vec<f64> = faces.iter().map(|&f| center_xy(&record, f)).collect();
        sums.sort_by(f64::total_cmp);
        sums
    }).collect();
    sides.sort_by(|a, b| a[0].total_cmp(&b[0]));
    for sides in sides {
        print!("\t{}", sides.len());
        for sum in sides {
            print!("\t{sum}");
        }
    }
    let (_, imported) = to_kernel(k, &record, true)?;
    assert_unique(&record, &imported);
    println!();
    Ok(record)
}

fn assert_unique(record: &Brep, order: &Order) {
    assert_eq!(order.record_faces().len(), record.faces.len());
    assert_eq!(order.record_edges().len(), record.edges.len());
    assert_eq!(order.record_vertices().len(), record.vertices.len());
}

fn center_xy(record: &Brep, face: u32) -> f64 {
    let Loop::Edges { edges } = &record.faces[face as usize].loops[0] else { unreachable!() };
    let sum = edges.iter().flat_map(|u| record.edges[u.edge as usize].vertices)
        .map(|v| {
            let [x, y, _] = record.vertices[v as usize].point;
            x + y
        }).sum::<f64>();
    sum / (2 * edges.len()) as f64
}

fn one_shell(mut record: Brep) -> Result<Brep, Box<dyn std::error::Error>> {
    let common: Vec<_> = record.edges.iter().enumerate().filter(|(_, edge)| edge.vertices.iter().all(|&vertex| {
        let [x, y, _] = record.vertices[vertex as usize].point;
        x == 2. && y == 2.
    })).map(|(index, _)| index).collect();
    let &[shared, duplicate] = common.as_slice() else { panic!("expected two copies of the common edge") };
    let (kept, removed) = (record.edges[shared].vertices, record.edges[duplicate].vertices);
    assert_eq!(kept.map(|v| record.vertices[v as usize].point), removed.map(|v| record.vertices[v as usize].point));
    for edge in &mut record.edges {
        edge.vertices = edge.vertices.map(|v| removed.iter().position(|&old| old == v).map_or(v, |i| kept[i]));
    }
    for face in &mut record.faces {
        for boundary in &mut face.loops {
            if let Loop::Edges { edges } = boundary {
                for edge in edges.iter_mut().filter(|edge| edge.edge as usize == duplicate) {
                    edge.edge = shared as u32;
                }
            }
        }
    }
    let mut all = Vec::new();
    for shell in record.shells {
        let Shell::Faces { faces, wires } = shell else { unreachable!() };
        assert!(wires.is_empty());
        all.extend(faces);
    }
    record.shells = vec![Shell::Faces { faces: all, wires: vec![] }];
    record.regions = vec![Region { shells: vec![0], void: false }, Region { shells: vec![0], void: false }];
    Ok(record.canonical()?.brep)
}
