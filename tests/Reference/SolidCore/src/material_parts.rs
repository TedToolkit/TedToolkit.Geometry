//! Replays portable material subsets and compound correspondence on pinned SolidCore.

use solidcore::{Kernel, Vec3, boolean::api_brep::boolean_difference, primitive::api_primitives::create_box};
use solidcore_convert::brep::to_record;
use solidcore_ops::Body;
use solidcore_record::brep::{Brep, Curve, Curve2, Edge, Face, Loop, OrientedEdge, OrientedFace,
    Region, Shell, Surface, VERSION, Vertex, part::{Part, compound}};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let outer = create_box(&mut k, Vec3::ZERO, 8., 8., 8.)?;
    let cutter = create_box(&mut k, Vec3::new(2., 2., 2.), 4., 4., 4.)?;
    let mut wall = boolean_difference(&mut k, outer, cutter)?;
    let stock = to_record(&mut k, &mut wall)?.0;
    let mut small = create_box(&mut k, Vec3::new(3., 3., 3.), 2., 2., 2.)?;
    let island = to_record(&mut k, &mut small)?.0;
    let mut apart = create_box(&mut k, Vec3::new(10., 2., 1.), 2., 3., 4.)?;
    let apart = to_record(&mut k, &mut apart)?.0;

    let mut nested = compound(&[&stock, &island])?.brep;
    let cavity = nested.regions.iter().position(|r| r.void).expect("the stock has a cavity");
    let island_shell = nested.regions[2].shells[0];
    nested.regions[0].shells.retain(|&s| s != island_shell);
    nested.regions[cavity].shells.push(island_shell);
    let nested = nested.canonical()?.brep;
    export("nested-body", &nested)?;
    for (name, selection) in [
        ("stock", &[1][..]), ("island", &[2][..]), ("nested", &[1, 2][..]),
        ("nested-reversed", &[2, 1][..]),
    ] {
        observe(name, &nested.part(selection)?, true)?;
    }
    println!("empty\t{}", u8::from(nested.part(&[]).is_err()));
    print!("invalid-selections");
    for selection in [&[0][..], &[cavity][..], &[1, 1][..], &[99][..]] {
        print!("\t{}", u8::from(nested.part(selection).is_err()));
    }
    println!();

    let mut owned = stock.clone();
    add_wire(&mut owned, 1, [[0.5, 0.5, 0.5], [1.5, 0.5, 0.5]]);
    add_sheet(&mut owned, 1);
    let shell = owned.shells.len() as u32;
    let vertex = owned.vertices.len() as u32;
    owned.vertices.push(Vertex { point: [0.75, 1.25, 0.5], tolerance: 1e-8 });
    owned.shells.push(Shell::Vertex { vertex });
    owned.regions[1].shells.push(shell);
    let owned = owned.canonical()?.brep;
    export("owned-body", &owned)?;
    observe("owned-lower", &owned.part(&[1])?, false)?;

    let mut wire = Brep {
        version: VERSION, tolerance: 0.03125, regions: vec![Region { shells: vec![], void: false }],
        shells: vec![], faces: vec![], edges: vec![], vertices: vec![],
    };
    add_wire(&mut wire, 0, [[0., 0., 10.], [2., 0., 10.]]);
    wire.validate()?;
    export("wire-body", &wire)?;
    export("stock-body", &stock)?;
    export("apart-body", &apart)?;
    observe("compound", &compound(&[&wire, &stock, &apart])?, true)?;
    observe("compound-reversed", &compound(&[&apart, &stock, &wire])?, true)?;
    println!("compound-empty\t{}", u8::from(compound(&[]).is_err()));
    println!("compound-wire-only\t{}", u8::from(compound(&[&wire]).is_err()));
    Ok(())
}

fn add_wire(body: &mut Brep, owner: usize, [start, end]: [[f64; 3]; 2]) {
    let vertex = body.vertices.len() as u32;
    let edge = body.edges.len() as u32;
    let shell = body.shells.len() as u32;
    body.vertices.extend([start, end].map(|point| Vertex { point, tolerance: 1e-8 }));
    body.edges.push(Edge {
        curve: Curve::Line { start, end }, nurbs: None, interval: [0., 1.],
        vertices: [vertex, vertex + 1], tolerance: 1e-8, uses: vec![],
    });
    body.shells.push(Shell::Wire { edges: vec![edge] });
    body.regions[owner].shells.push(shell);
}

fn add_sheet(body: &mut Brep, owner: usize) {
    let uv = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
    let points = uv.map(|[u, v]| [0.5 + u, 0.5 + v, 0.75]);
    let (vertex, face, shell) = (body.vertices.len() as u32, body.faces.len() as u32, body.shells.len() as u32);
    body.vertices.extend(points.map(|point| Vertex { point, tolerance: 1e-8 }));
    let mut edges = Vec::new();
    for i in 0..4 {
        let j = (i + 1) % 4;
        edges.push(OrientedEdge {
            edge: body.edges.len() as u32,
            forward: true,
            pcurve: Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![uv[i], uv[j]] },
        });
        body.edges.push(Edge {
            curve: Curve::Line { start: points[i], end: points[j] }, nurbs: None, interval: [0., 1.],
            vertices: [vertex + i as u32, vertex + j as u32], tolerance: 1e-8, uses: vec![],
        });
    }
    body.faces.push(Face {
        surface: Surface::Plane { origin: points[0], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] },
        nurbs: None, domain: [[0., 1.], [0., 1.]], loops: vec![Loop::Edges { edges }],
    });
    body.shells.push(Shell::Faces { faces: vec![OrientedFace { face, forward: true }], wires: vec![] });
    body.regions[owner].shells.push(shell);
}

fn export(name: &str, body: &Brep) -> Result<(), serde_json::Error> {
    println!("{name}\t{}", serde_json::to_string(body)?);
    Ok(())
}

fn observe(name: &str, part: &Part, measure: bool) -> Result<(), Box<dyn std::error::Error>> {
    let b = &part.brep;
    let volume = if measure { Body::from_record(b, false)?.0.volume(1e-7)? } else { -1. };
    print!("{name}\t{}\t{}\t{}", b.tolerance, b.shells.len(), b.regions.len());
    for region in &b.regions {
        print!("\t{}", u8::from(region.void));
        print_indices(&region.shells);
    }
    for indices in [&part.faces, &part.edges, &part.vertices] {
        print_indices(indices);
    }
    println!("\t{volume:.17e}");
    Ok(())
}

fn print_indices(indices: &[u32]) {
    print!("\t{}", indices.len());
    for index in indices {
        print!("\t{index}");
    }
}
