use solidcore::{Kernel, eval::{Curve as EvalCurve, CurveEval, pcurve}, mass::integrator::properties::brep_area};
use solidcore_convert::{brep::to_kernel_body, curve2};
use solidcore_ops::pcurve::{TrimFace, Trims};
use solidcore_record::brep::{Curve2, Loop};
use solidcore_step::{geom::Curve, p21, read::{Reader, Units}, topology::read_solid_with, units};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(include_str!("../../Step/step_spline_seam.stp"))?;
    let solid = read_solid_with(&exchange, 88, units::Context::default(), &CylinderTrims)?;
    let record = &solid.brep;
    let mut kernel = Kernel::new(&Default::default());
    let mut body = to_kernel_body(&mut kernel, record, false)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Spline cylinder area: {error:?}"))?;
    emit("shell", &[record.vertices.len() as f64, record.edges.len() as f64, record.faces.len() as f64, area]);
    let Loop::Edges { edges } = &record.faces[0].loops[0] else { return Err("Expected an edge loop".into()); };
    let seam = record.edges.iter().position(|edge| edge.vertices[0] != edge.vertices[1]).ok_or("Seam edge")?;
    for usage in edges.iter().filter(|usage| usage.edge as usize == seam) {
        let [lo, hi] = record.edges[seam].interval;
        let trim = curve2(&usage.pcurve);
        let mut row = Vec::new();
        for fraction in [0., 0.25, 0.5, 0.75, 1.] {
            row.extend(pcurve::eval(&trim, lo + fraction * (hi - lo)).ok_or("Seam sample")?);
        }
        emit(if usage.forward { "seam-forward" } else { "seam-reverse" }, &row);
    }
    let source = Reader::new(&exchange, Units::default()).curve(30)?;
    let Curve::BSpline(bottom) = &*source else { return Err("Expected the original rational spline curve".into()); };
    let knots = bottom.knots.iter().zip(&bottom.multiplicities)
        .flat_map(|(&knot, &count)| std::iter::repeat_n(knot, count)).collect();
    let homogeneous = bottom.points.iter().zip(bottom.weights.as_ref().ok_or("Weights")?)
        .map(|(&[x, y, z], &w)| [x * w, y * w, z * w, w]).collect();
    let bottom = EvalCurve::RationalSpline { knots, homogeneous };
    for start in [1., 3.] {
        let restarted = pcurve::restart_curve(&bottom, start)?;
        let eval = CurveEval::new(&restarted)?;
        let mut row = Vec::new();
        for offset in [0., 0.5, 1., 1.5, 2.] {
            let t = start + offset;
            let point = eval.point(t).ok_or("Restarted edge sample")?;
            row.extend([t, point.x, point.y, point.z]);
        }
        emit(&format!("restarted-{start}"), &row);
    }
    let (planned, stats) = plan(record, &MeshTolerance::chord(0.005), 15.0)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed spline seam: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh("mesh", &mesh);
    Ok(())
}

// Supply exact trims to the pinned reader's callback on this cylinder's [0,4] x [0,2] chart.
struct CylinderTrims;

impl Trims for CylinderTrims {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        Ok(face.loops.iter().map(|boundary| boundary.iter().map(|usage| {
            let edge = &face.edges[usage.edge as usize];
            let [lo, hi] = edge.interval;
            let [a, b] = edge.vertices.map(|i| face.vertices[i as usize][2]);
            let points = if edge.vertices[0] == edge.vertices[1] {
                vec![[0., a], [4., a]]
            } else if usage.forward {
                vec![[4., a], [4., (a + b) / 2.], [4., b]]
            } else {
                vec![[0., a], [0., b]]
            };
            let knots = [vec![lo; points.len()], vec![hi; points.len()]].concat();
            Curve2::Spline { knots, points }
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
