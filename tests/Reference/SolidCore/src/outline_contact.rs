#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-step/src/assembly/touching.rs"]
mod touching;

use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Loop, OrientedEdge, Surface, Vertex};
use solidcore_step::{p21, topology::read_solid, units::Context};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    graph("loop-chain", &[vec![1, 2, 3], vec![2, 5, 6], vec![6, 9]], &[true; 3], true);
    graph("loop-cycle", &[vec![8, 4, 2, 1], vec![4, 9, 2]], &[true; 2], true);
    graph("loop-wrong-side", &[vec![1, 2, 3], vec![2, 5], vec![5, 6]], &[true, true, false], true);
    graph("loop-period-apart", &[vec![1, 2, 3], vec![2, 5]], &[true; 2], false);
    graph("loop-mixed", &[vec![1, 2, 3, 4], vec![2, 9, 4], vec![20, 21], vec![21, 22]], &[true; 4], true);

    let exchange = p21::parse(include_str!("../../Step/step_faceted.stp"))?;
    for (key, id) in [("note-joined", 364), ("note-left", 374), ("note-chain", 384)] {
        let result = read_solid(&exchange, id, Context::default())?;
        let joined = result.notes.iter().find(|n| n.contains("made one loop"));
        let count = joined.and_then(|n| n.split_whitespace().next()?.parse::<usize>().ok()).unwrap_or(0);
        if let Some(note) = result.notes.iter().find(|n| n.contains("loops touch at")) {
            let (prefix, after) = note.split_once(": its loops touch at (").ok_or("Missing face witness")?;
            let face: u64 = prefix.strip_prefix("face #").ok_or("Missing face origin")?.parse()?;
            let (point, _) = after.split_once(") mm").ok_or("Missing witness point")?;
            println!("{key}\t{count}\t{face}\t{}", point.replace(", ", "\t"));
        } else {
            println!("{key}\t{count}\t-1\t0\t0\t0");
        }
        if matches!(id, 364 | 374) {
            outline(if id == 364 { "outline-pinch" } else { "outline-vertex" }, &result.brep)?;
        }
    }

    let cylinder = solidcore_ops::make_cylinder([0.; 3], 3., 5.)?.to_record()?.0;
    outline("outline-seam", &cylinder)?;
    outline("outline-edge", &separated_sheet(0.09375))?;
    outline("outline-edge-miss", &separated_sheet(0.25))?;
    Ok(())
}

fn graph(key: &str, loops: &[Vec<u32>], sound: &[bool], same_place: bool) {
    let plan = touching::join(loops, Some(0), sound, &|_, _| same_place);
    print!("{key}\t{}", plan.walks.len());
    for (keep, walk) in plan.walks {
        print!("\t{keep}\t{}", walk.len());
        for (l, k) in walk { print!("\t{l}\t{k}"); }
    }
    print!("\t{}", plan.left.len());
    for v in plan.left { print!("\t{v}"); }
    println!();
}

fn outline(key: &str, record: &Brep) -> Result<(), Box<dyn Error>> {
    let mut kernel = solidcore::Kernel::new(&Default::default());
    let (body, order) = solidcore_convert::brep::to_kernel(&mut kernel, record, true)?;
    match solidcore_ops::offset::outline_touch(&kernel, &body)? {
        Some([x, y, z]) => println!("{key}\t1\t{x:.17e}\t{y:.17e}\t{z:.17e}"),
        None => println!("{key}\t0\t0\t0\t0"),
    }
    if key.starts_with("outline-edge") {
        let edge = order.edges[0];
        let vertex = order.vertices[4];
        let point = solidcore::topology::vertex::point(&body, vertex)?;
        let nearest = solidcore::query::edge::closest_point(&kernel, &body, edge, point)?.ok_or("Expected the bounded edge foot")?;
        let vertex_tol = solidcore::topology::vertex::tolerance(&body, vertex)?;
        let edge_tol = solidcore::topology::edge::tolerance(&body, edge)?;
        let on = solidcore::query::api_queries::vertex_on_edge(&kernel, &body, vertex, edge)?;
        println!("{key}-reach\t{}\t{:.17e}\t{vertex_tol:.17e}\t{edge_tol:.17e}", u8::from(on), nearest.distance);
    }
    Ok(())
}

fn separated_sheet(gap: f64) -> Brep {
    let outer = [[0., 0.], [10., 0.], [10., 8.], [0., 8.]];
    let mut b = super::planar_sheet(
        Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] },
        [[0., 10.], [0., 8.]], outer, outer.map(|[x, y]| [x, y, 0.]),
    );
    // The record carries intersection tolerances, twice the kernel's per-entity zone.
    b.edges[0].tolerance = 0.125;
    let inner = [[3., gap], [2., 2.], [4., 2.]];
    b.vertices.extend(inner.iter().enumerate().map(|(i, &[x, y])| Vertex { point: [x, y, 0.], tolerance: if i == 0 { 0.125 } else { 1e-7 } }));
    let mut loop_ = Vec::new();
    for i in 0..inner.len() {
        let j = (i + 1) % inner.len();
        let idx = i as u32 + 4;
        b.edges.push(Edge { curve: Curve::Line { start: b.vertices[idx as usize].point, end: b.vertices[j + 4].point },
            nurbs: None, interval: [0., 1.], vertices: [idx, j as u32 + 4], tolerance: 1e-7,
            uses: vec![EdgeUseRef { face: 0, r#loop: 1, position: i as u32, upper: false }] });
        loop_.push(OrientedEdge { edge: idx, forward: true,
            pcurve: Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![inner[i], inner[j]] } });
    }
    b.faces[0].loops.push(Loop::Edges { edges: loop_ });
    b
}
