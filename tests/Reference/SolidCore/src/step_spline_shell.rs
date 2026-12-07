use solidcore::{Kernel, eval::{SurfaceEval, pcurve}, mass::integrator::properties::brep_area};
use solidcore_convert::{brep::to_kernel_body, curve2, surface};
use solidcore_ops::pcurve::{TrimFace, Trims};
use solidcore_record::brep::{Brep, Curve2, Loop, Surface};
use solidcore_step::{
    geom::{Associated, Curve}, p21, read::{Reader, Units}, topology::read_solid_with, units,
};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(include_str!("../../Step/step_spline_shell.stp"))?;
    let mut reader = Reader::new(&exchange, Units::default());
    let source = reader.curve(41)?;
    let Curve::SurfaceCurve { associated, .. } = &*source else { return Err("Expected a shared surface curve".into()); };
    let raw = |i| {
        let Some(Associated::Pcurve(trim)) = associated.get(i) else { return Err("Expected a STEP parameter curve"); };
        let (a, b) = (trim.curve.point(7.).ok_or("Trim start")?, trim.curve.point(11.).ok_or("Trim end")?);
        let ends = if a[1] <= b[1] { [a, b] } else { [b, a] };
        Ok(ends.map(|[u, v, _]| [u, v]))
    };
    let provider = FixtureTrims { shared: [raw(1)?, raw(0)?] };
    for (id, prefix) in [(88, ""), (312, "twin-")] {
        let solid = read_solid_with(&exchange, id, units::context(&exchange, 27), &provider)?;
        if id == 312 && !solid.notes.iter().any(|note| note.contains("1 edges the file writes twice")) {
            return Err(format!("Expected one merged spline edge: {:?}", solid.notes).into());
        }
        observe(prefix, &solid.brep)?;
        if id == 88 {
            super::step_voids::observe_written("spline-sheet", &solid.brep)?;
        }
    }
    Ok(())
}

fn observe(prefix: &str, record: &Brep) -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::new(&Default::default());
    let mut body = to_kernel_body(&mut kernel, record, false)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Spline sheet area: {error:?}"))?;
    emit(&format!("{prefix}shell"), &[record.vertices.len() as f64, record.edges.len() as f64, record.faces.len() as f64, area]);

    let [first, second] = record.faces.as_slice() else { return Err("Expected adjacent faces".into()); };
    let (Loop::Edges { edges: a }, Loop::Edges { edges: b }) = (&first.loops[0], &second.loops[0])
        else { return Err("Expected the two edge loops".into()); };
    let first_use = a.iter().find(|usage| b.iter().any(|other| other.edge == usage.edge)).ok_or("Shared edge")?;
    let second_use = b.iter().find(|usage| usage.edge == first_use.edge).ok_or("Second use")?;
    let [lo, hi] = record.edges[first_use.edge as usize].interval;
    for (i, (face, usage)) in [(first, first_use), (second, second_use)].into_iter().enumerate() {
        let trim = curve2(&usage.pcurve);
        let eval = SurfaceEval::new(&surface(face.parameters())?)?;
        let mut row = vec![f64::from(!usage.forward)];
        for s in [0., 0.25, 0.5, 0.75, 1.] {
            let uv = pcurve::eval(&trim, lo + s * (hi - lo)).ok_or("Final trim")?;
            let xyz = eval.point(uv).ok_or("Lifted trim")?;
            row.extend([uv[0], uv[1], xyz.x, xyz.y, xyz.z]);
        }
        emit(&format!("{prefix}shared-use-{i}"), &row);
    }
    let (planned, stats) = plan(record, &MeshTolerance::chord(0.005), 15.0)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed spline shell: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh(&format!("{prefix}mesh"), &mesh);
    Ok(())
}

// SolidCore's STEP reader delegates missing spline pcurves to Trims. For this fixture the chart
// inverses are explicit, and the file's shared-edge pcurves exercise native assembly's knot repair.
struct FixtureTrims {
    shared: [[[f64; 2]; 2]; 2],
}

impl Trims for FixtureTrims {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        let rational = matches!(face.surface, Surface::RationalSpline { .. });
        Ok(face.loops.iter().map(|boundary| boundary.iter().map(|usage| {
            let edge = &face.edges[usage.edge as usize];
            let [lo, hi] = edge.interval;
            let [a, b] = edge.vertices.map(|i| face.vertices[i as usize]);
            let points = if a[0] == 1. && b[0] == 1. {
                let [first, last] = self.shared[usize::from(rational)];
                if a[1] <= b[1] { [first, last] } else { [last, first] }
            } else {
                [a, b].map(|[x, y, _]| [if rational { (x - 1.) / (3. - x) } else { x }, y])
            };
            Curve2::Spline { knots: vec![lo, lo, hi, hi], points: points.to_vec() }
        }).collect()).collect())
    }
}

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
