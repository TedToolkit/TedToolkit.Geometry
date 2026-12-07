use solidcore::{Kernel, mass::integrator::properties::brep_area};
use solidcore_convert::brep::to_kernel_body;
use solidcore_record::{
    brep::{Curve, Edge, Loop, Region, Shell, Surface, Vertex, envelope},
    native::{Runtime, Saved, decode, encode},
};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    // The topology of brep/tests.rs::sheet_with_lower_forms, with geometric pcurves on the sheet.
    let uv = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
    let plane = Surface::Plane {
        origin: [0.0; 3], u_axis: [1.0, 0.0, 0.0], v_axis: [0.0, 1.0, 0.0],
    };
    let mut record = super::planar_sheet(plane, [[0.0, 1.0], [0.0, 1.0]], uv, uv.map(|[u, v]| [u, v, 0.0]));
    record.vertices.extend([[2.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.5, 0.5, 0.0], [5.0, 5.0, 5.0]]
        .map(|point| Vertex { point, tolerance: 1e-7 }));
    record.edges.push(Edge {
        curve: Curve::Line { start: [2.0, 0.0, 0.0], end: [3.0, 0.0, 0.0] },
        nurbs: None, interval: [0.0, 1.0], vertices: [4, 5], tolerance: 1e-7, uses: vec![],
    });
    record.faces[0].loops.push(Loop::Vertex { vertex: 6 });
    record.shells.push(Shell::Wire { edges: vec![4] });
    record.shells.push(Shell::Vertex { vertex: 7 });
    record.regions[0].shells.extend([1, 2]);

    let saved = Saved {
        solid: record.clone(),
        runtime: Runtime { size: 0.0, coarse_missing: None },
        metadata: envelope::Metadata {
            version: envelope::VERSION, color: None, paint: None, boundaries: None,
            face_sources: None, history: None, preserve_boundaries: false,
        },
    };
    let round_trip = decode(&encode(&saved)?)?.solid == record;
    println!("structure\t{}\t{}\t{}\t{}\t{}\t{}", record.vertices.len(), record.edges.len(),
        record.faces.len(), record.faces[0].loops.len(), record.shells.len(), u8::from(round_trip));

    let (planned, stats) = plan(&record, &MeshTolerance::chord(0.005), 9.0)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed lower forms: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh("mesh", &mesh);
    println!("wire\t{}\t{}", mesh.edges.len(), mesh.edges[4].len());

    let mut kernel = Kernel::default();
    let refusal = to_kernel_body(&mut kernel, &record, false).err().ok_or("Mixed import unexpectedly succeeded")?;
    if !refusal.to_string().contains("wire and vertex shells") {
        return Err(refusal.into());
    }
    println!("mixed-import-refused\t1");

    let mut only_sheet = record.clone();
    only_sheet.regions[0].shells.truncate(1);
    only_sheet.shells.truncate(1);
    only_sheet.edges.truncate(4);
    only_sheet.vertices = only_sheet.vertices.iter().enumerate()
        .filter_map(|(index, vertex)| (index < 4 || index == 6).then_some(vertex.clone())).collect();
    only_sheet.faces[0].loops[1] = Loop::Vertex { vertex: 4 };
    let mut body = to_kernel_body(&mut kernel, &only_sheet, false)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|e| format!("vertex-loop sheet area: {e:?}"))?;
    println!("sheet-area\t{area:.17}");

    let mut bad = record.clone();
    bad.faces[0].loops.swap(0, 1);
    let outer_vertex_loop = bad.validate().is_err();
    bad = record.clone();
    bad.shells[1] = Shell::Wire { edges: vec![0] };
    let face_wire = bad.validate().is_err();
    bad = record.clone();
    bad.shells[2] = Shell::Vertex { vertex: 8 };
    let missing_vertex = bad.validate().is_err();
    bad = record.clone();
    bad.regions.push(Region { shells: vec![2], void: false });
    let shared_vertex_shell = bad.validate().is_err();
    println!("invalid\t{}\t{}\t{}\t{}", u8::from(outer_vertex_loop), u8::from(face_wire),
        u8::from(missing_vertex), u8::from(shared_vertex_shell));
    Ok(())
}
