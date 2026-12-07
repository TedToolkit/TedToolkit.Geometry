use solidcore_record::brep::{Brep, Curve, Curve2, Loop, Shell};
use solidcore_tess::{MeshTolerance, plan};
use std::collections::BTreeSet;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let baseline = solidcore_ops::make_box([0.; 3], [10., 6., 4.])?.to_record()?.0;
    let face = baseline.faces.iter().position(|f| {
        let Loop::Edges { edges } = &f.loops[0] else { return false };
        edges.iter().all(|oe| baseline.edges[oe.edge as usize].vertices.iter().all(|&v| baseline.vertices[v as usize].point[0] == 0.))
    }).ok_or("The box is missing its X-minimum face")?;
    let edge = baseline.edges.iter().position(|e| {
        let points = e.vertices.map(|v| baseline.vertices[v as usize].point);
        points.contains(&[0., 0., 0.]) && points.contains(&[10., 0., 0.])
    }).ok_or("The box is missing its X-axis edge")?;
    let size = 152_f64.sqrt();

    observe("box", &baseline, size)?;
    let mut bad_trim = baseline.clone();
    move_trim(&mut bad_trim, face)?;
    observe("shifted-trim", &bad_trim, size)?;

    let mut bad_shared = baseline.clone();
    bad_shared.edges[edge].interval.reverse();
    observe("bad-shared-edge", &bad_shared, size)?;

    let mut bad_wire = baseline.clone();
    let free_index = bad_wire.edges.len() as u32;
    let mut free = baseline.edges[edge].clone();
    free.uses.clear();
    bad_wire.edges.push(free.clone());
    free.interval.reverse();
    bad_wire.edges.push(free);
    let shell = bad_wire.shells.len() as u32;
    bad_wire.shells.push(Shell::Wire { edges: vec![free_index, free_index + 1] });
    bad_wire.regions[0].shells.push(shell);
    observe("bad-wire", &bad_wire, size)?;

    let fail = &mut bad_wire.edges[free_index as usize + 1];
    let [a, b] = fail.vertices.map(|v| bad_wire.vertices[v as usize].point);
    fail.interval = [0., 1.];
    fail.nurbs = None;
    fail.curve = Curve::RationalSpline {
        knots: vec![0., 0., 1., 1.],
        homogeneous: vec![[a[0], a[1], a[2], 1.], [-b[0], -b[1], -b[2], -1.]],
    };
    observe("bad-wire-projective", &bad_wire, size)?;

    let mut bad_box = baseline;
    for face in 0..bad_box.faces.len() {
        move_trim(&mut bad_box, face)?;
    }
    observe("bad-box", &bad_box, size)?;
    Ok(())
}

fn move_trim(body: &mut Brep, face: usize) -> Result<(), Box<dyn Error>> {
    let Loop::Edges { edges } = &mut body.faces[face].loops[0] else { return Err("Expected an edge loop".into()) };
    match &mut edges[0].pcurve {
        Curve2::Spline { points, .. } => points.iter_mut().for_each(|p| p[0] += 1.),
        Curve2::RationalSpline { homogeneous, .. } => homogeneous.iter_mut().for_each(|p| p[0] += p[2]),
    }
    Ok(())
}

fn observe(key: &str, body: &Brep, size: f64) -> Result<(), Box<dyn Error>> {
    let result = plan(body, &MeshTolerance::chord(0.01), size);
    if key == "bad-box" {
        if result.is_ok() { return Err("The whole box was expected to fail".into()); }
        println!("{key}\t0");
        return Ok(());
    }
    let (plan, stats) = result?;
    let (mesh, refused) = plan.welded()?;
    if !refused.is_empty() { return Err(format!("Evaluation refused faces: {refused:?}").into()); }
    let faces = mesh.tri_face.iter().copied().collect::<BTreeSet<_>>();
    let area = mesh.triangles.iter().map(|triangle| {
        let [a, b, c] = triangle.map(|k| {
            let p = mesh.positions[k as usize];
            [p.x, p.y, p.z]
        });
        let n = super::cross(super::sub(b, a), super::sub(c, a));
        super::dot(n, n).sqrt() / 2.
    }).sum::<f64>();
    let empty = plan.edges.iter().filter(|edge| edge.is_empty()).count();
    println!("{key}\t1\t{}\t{}\t{}\t{}\t{empty}\t{area:.17e}", faces.len(), stats.unmeshed.len(),
        stats.unsampled_edges.len(), plan.edges.len() - empty);
    Ok(())
}
