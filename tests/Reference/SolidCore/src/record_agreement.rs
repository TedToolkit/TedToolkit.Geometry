// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the sampled decisions in solidcore/src/eval/agreement.rs.

use solidcore::eval::{SurfaceEval, pcurve};
use solidcore::kernel::UpstreamFixes;
use solidcore_ops::{make_box, make_cylinder, record_check, session};
use solidcore_record::brep::{Curve2, Loop, Surface, Vertex};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let (cube, _) = make_box([0.; 3], [2., 3., 4.])?.to_record()?;
    let (cylinder, _) = make_cylinder([0.; 3], 2., 3.)?.to_record()?;
    for name in ["box", "cylinder", "edge-start", "edge-end", "vertex-limit", "trim-start", "trim-middle", "trim-end",
        "clockwise", "two-outers", "point-loop", "period-jump", "empty"] {
        let mut record = if matches!(name, "cylinder" | "period-jump") { cylinder.clone() } else { cube.clone() };
        match name {
            "edge-start" | "edge-end" | "vertex-limit" => {
                let end = usize::from(name == "edge-end");
                let index = record.edges[0].vertices[end] as usize;
                record.vertices[index].point[0] += 0.25;
                if name == "vertex-limit" {
                    record.vertices[index].tolerance = 0.25;
                }
            }
            "trim-start" | "trim-middle" | "trim-end" => {
                let Loop::Edges { edges } = &mut record.faces[0].loops[0] else {
                    return Err("Expected the first face's edge loop".into());
                };
                let use_ = &mut edges[0];
                let pc = solidcore_convert::curve2(&use_.pcurve);
                let [lo, hi] = use_.pcurve.interval().ok_or("Missing pcurve interval")?;
                let mut a = pcurve::eval(&pc, lo).ok_or("Missing UV start")?;
                let mut b = pcurve::eval(&pc, hi).ok_or("Missing UV end")?;
                let mut m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
                match name {
                    "trim-start" => a[1] += 0.25,
                    "trim-middle" => m[1] += 0.5,
                    _ => { b[1] += 0.25; m[1] -= 0.125; }
                }
                use_.pcurve = Curve2::Spline { knots: vec![lo, lo, lo, hi, hi, hi], points: vec![a, m, b] };
            }
            "clockwise" | "empty" => {
                let Loop::Edges { edges } = &mut record.faces[0].loops[0] else {
                    return Err("Expected the first face's edge loop".into());
                };
                if name == "empty" {
                    *edges = vec![edges[0].clone(); 2];
                    edges[1].forward = !edges[1].forward;
                } else {
                    edges.reverse();
                    for u in edges { u.forward = !u.forward; }
                }
            }
            "two-outers" => {
                let repeated = record.faces[0].loops[0].clone();
                record.faces[0].loops.push(repeated);
            }
            "point-loop" => {
                let vertex = record.vertices.len() as u32;
                record.vertices.push(Vertex { point: [7., 7., 7.], tolerance: 1e-6 });
                record.faces[0].loops.push(Loop::Vertex { vertex });
            }
            "period-jump" => {
                let face = record.faces.iter_mut().find(|f| matches!(f.surface, Surface::Cylinder { .. }))
                    .ok_or("Missing cylinder support")?;
                let surface = solidcore_convert::surface(face.parameters())?;
                let period = SurfaceEval::new(&surface)?.domain().period;
                let axis = period.iter().position(Option::is_some).ok_or("Missing period")?;
                let shift = period[axis].ok_or("Missing period")?;
                let Loop::Edges { edges } = &mut face.loops[0] else { return Err("Expected the wall loop".into()); };
                match &mut edges[0].pcurve {
                    Curve2::Spline { points, .. } => {
                        for point in points { point[axis] += shift; }
                    }
                    Curve2::RationalSpline { homogeneous, .. } => {
                        for point in homogeneous { point[axis] += shift * point[2]; }
                    }
                }
            }
            _ => {}
        }
        let result = record_check::agreement(&record);
        summarize(name, result)?;
    }
    Ok(())
}

fn summarize(name: &str, result: Result<(), record_check::Mismatch>) -> Result<(), Box<dyn Error>> {
    use record_check::{Problem, Record};
    let Err(mismatch) = result else {
        println!("{name}\t0\t-1\t-1\t-1\t-1\t0");
        return Ok(());
    };
    let (code, measure) = match mismatch.problem {
        Problem::Unevaluable(_) => (1, 0.),
        Problem::Off { what, gap, .. } => (match what {
            "curve start misses its start vertex" => 2,
            "curve end misses its end vertex" => 3,
            "pcurve start lifts off its edge's curve" => 4,
            "pcurve middle lifts off its edge's curve" => 5,
            "pcurve end lifts off its edge's curve" => 6,
            "vertex lies off its face's surface" => 7,
            _ => return Err(what.into()),
        }, gap),
        Problem::Period { gap, period } => (8, gap / period),
        Problem::Empty { area } => (9, area),
        Problem::Turn { outer, area } => (if outer { 10 } else { 11 }, area),
    };
    let (edge, face, loop_, trim) = match mismatch.record {
        Record::Edge(i) => (i64::from(i), -1, -1, -1),
        Record::Face(i) => (-1, i64::from(i), -1, -1),
        Record::Use { face, r#loop, position } => (-1, i64::from(face), i64::from(r#loop), i64::from(position)),
        Record::Loop { face, r#loop } | Record::VertexLoop { face, r#loop } => (-1, i64::from(face), i64::from(r#loop), -1),
    };
    let measured = if measure.is_finite() { measure } else { -1. };
    println!("{name}\t{code}\t{edge}\t{face}\t{loop_}\t{trim}\t{measured:.17e}");
    Ok(())
}
