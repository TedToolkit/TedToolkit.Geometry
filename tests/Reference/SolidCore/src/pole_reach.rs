use solidcore::eval::{CurveEval, SurfaceEval, uv::degenerate_within};
use solidcore_record::brep::{Brep, Loop, Surface};
use solidcore_tess::{MeshSpec, MeshTolerance, WeldedMesh, mesh};
use std::{collections::{BTreeMap, BTreeSet}, error::Error, fs::File, path::Path};

const SLIVER: usize = 330;

pub fn run(path: &Path) -> Result<(), Box<dyn Error>> {
    let body: Brep = serde_json::from_reader(File::open(path)?)?;
    body.validate()?;
    let face = &body.faces[SLIVER];
    let [Loop::Edges { edges }] = face.loops.as_slice() else { return Err("The sliver has different loops".into()) };
    let mut ids = BTreeSet::new();
    let vertices: Vec<_> = edges.iter().flat_map(|trim| body.edges[trim.edge as usize].vertices)
        .filter(|index| ids.insert(*index)).map(|index| &body.vertices[index as usize]).collect();

    print!("sliver-vertices");
    for vertex in &vertices {
        for value in vertex.point.into_iter().chain([vertex.tolerance]) {
            print!("\t{value:.17e}");
        }
    }
    println!();
    let Surface::Spline { points, .. } = &face.surface else { return Err("The sliver has a different support".into()) };
    let SurfaceEval::Eval(surface, _) = SurfaceEval::new(&solidcore_convert::surface(&face.surface)?)? else {
        return Err("The sliver did not produce a spline evaluator".into());
    };
    let reach = vertices[2].tolerance;
    print!("sliver-chart");
    for point in points.iter().flatten() {
        for value in point {
            print!("\t{value:.17e}");
        }
    }
    for v in [0.5, 0.875, 1.] {
        print!("\t{}\t{}", u8::from(degenerate_within(&surface, [0.5, v], 0, reach)?),
            u8::from(degenerate_within(&surface, [0.5, v], 0, 0.)?));
    }
    println!();

    let size = extent(&body)?;
    let (plan, _) = mesh(&body, &MeshSpec::chord(MeshTolerance::export_of(size).chord), size, None)?;
    let (welded, refused) = plan.welded()?;
    if !refused.is_empty() {
        return Err(format!("Some faces of the pinned sliver body were refused: {refused:?}").into());
    }
    super::measure_mesh("sliver-body", &welded);
    let mut remap = BTreeMap::new();
    let mut sheet = WeldedMesh::default();
    for (triangle, &owner) in welded.triangles.iter().zip(&welded.tri_face) {
        if owner as usize != SLIVER {
            continue;
        }
        sheet.triangles.push(triangle.map(|index| *remap.entry(index).or_insert_with(|| {
            let next = sheet.positions.len() as u32;
            sheet.positions.push(welded.positions[index as usize]);
            next
        })));
    }
    super::measure_mesh("sliver-sheet", &sheet);
    let face_count = welded.tri_face.iter().copied().collect::<BTreeSet<_>>().len();
    println!("sliver-body-face\t{face_count}\t{}", body.faces.len());
    Ok(())
}

pub(crate) fn extent(body: &Brep) -> Result<f64, Box<dyn Error>> {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut add = |point: [f64; 3]| {
        for i in 0..3 {
            low[i] = low[i].min(point[i]);
            high[i] = high[i].max(point[i]);
        }
    };
    for vertex in &body.vertices {
        add(vertex.point);
    }
    for edge in &body.edges {
        let curve = solidcore_convert::curve(edge.parameters())?;
        let evaluator = CurveEval::new(&curve)?;
        let [a, b] = edge.interval;
        for quarter in 1..4 {
            let p = evaluator.point(a + (b - a) * (f64::from(quarter) / 4.)).ok_or("A fixture edge could not be sampled")?;
            add([p.x, p.y, p.z]);
        }
    }
    Ok((high[0] - low[0]).hypot(high[1] - low[1]).hypot(high[2] - low[2]))
}
