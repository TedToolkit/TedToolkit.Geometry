use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, Vertex, VERSION};
use solidcore_tess::{EdgeCap, MeshSpec, MeshTolerance};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    emit_pole_reports()?;
    let corner = Curve::Spline {
        knots: vec![0., 0., 1. / 3., 1., 1.],
        points: vec![[10., 0., 4.], [10., 2., 20.], [10., 6., 4.]],
    };
    let ends = [[10., 0., 4.], [10., 6., 4.]];
    emit_edge_report("edge-depth", corner.clone(), ends, 0.01, 20., false)?;
    emit_edge_report("edge-chord-depth", corner, ends, 1e-8, 1e-3, false)?;
    let [start, end] = [[300.1, -4., 8.], [305.1, -4., 8.]];
    emit_edge_report("edge-nodes", Curve::Line { start, end }, [start, end], 0.01, 5., true)
}

fn emit_edge_report(key: &str, curve: Curve, points: [[f64; 3]; 2], chord: f64, body_size: f64, local_size: bool) -> Result<(), Box<dyn Error>> {
    let body = Brep {
        version: VERSION,
        tolerance: 1e-7,
        vertices: points.map(|point| Vertex { point, tolerance: 1e-7 }).into(),
        edges: vec![Edge { curve, nurbs: None, interval: [0., 1.], vertices: [0, 1], tolerance: 1e-7, uses: vec![] }],
        faces: vec![],
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Wire { edges: vec![0] }],
    };
    let (plan, stats) = if local_size {
        solidcore_tess::mesh(&body, &MeshSpec::chord(chord), body_size, Some(&|_| 1e-6))?
    } else {
        solidcore_tess::plan(&body, &MeshTolerance::chord(chord), body_size)?
    };
    let [cap] = stats.edges_capped.as_slice() else {
        return Err(format!("Expected exactly one {key} report: {stats:?}").into());
    };
    println!("{key}\t{}\t{}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{}", cap.edge, plan.edges[0].len(),
        u8::from(matches!(cap.cap, EdgeCap::Depth)), cap.sag, cap.excess, cap.tol, u8::from(cap.within));
    Ok(())
}

fn emit_pole_reports() -> Result<(), Box<dyn Error>> {
    for degree in [2, 4] {
        let surface = crate::corner_normals::pole(degree);
        let Surface::Spline { u_knots, v_knots, points } = &surface else { unreachable!() };
        let xyz = [[0., 0., 0.], [1., 1., 1.], [0., 0., 1.]];
        let indices = [[0, 0], [0, 1], [1, 2], [2, 0]];
        let uv = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
        let curves = [
            Curve::Spline { knots: vec![0., 0., 1., 1.], points: vec![xyz[0]; 2] },
            Curve::Spline { knots: v_knots.clone(), points: points[2].clone() },
            Curve::Spline { knots: u_knots.clone(), points: points.iter().rev().map(|row| row[degree]).collect() },
            Curve::Line { start: xyz[2], end: xyz[0] },
        ];
        let body = Brep {
            version: VERSION,
            tolerance: 1e-7,
            vertices: xyz.map(|point| Vertex { point, tolerance: 0. }).into(),
            edges: curves.into_iter().enumerate().map(|(i, curve)| Edge {
                curve, nurbs: None, interval: [0., 1.], vertices: indices[i], tolerance: 1e-7,
                uses: vec![EdgeUseRef { face: 0, r#loop: 0, position: i as u32, upper: false }],
            }).collect(),
            faces: vec![Face {
                surface, nurbs: None, domain: [[0., 1.], [0., 1.]],
                loops: vec![Loop::Edges { edges: (0..4).map(|i| OrientedEdge {
                    edge: i as u32, forward: true,
                    pcurve: Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![uv[i], uv[(i + 1) % 4]] },
                }).collect() }],
            }],
            regions: vec![Region { shells: vec![0], void: false }],
            shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        };
        let (plan, stats) = solidcore_tess::plan(&body, &solidcore_tess::MeshTolerance::chord(0.02), 3_f64.sqrt())?;
        if !stats.unmeshed.is_empty() || plan.faces.len() != 1 {
            return Err(format!("The pole report mesh failed: {stats:?}").into());
        }
        let (mesh, refused) = plan.evaluate();
        if !refused.is_empty() || mesh.triangles.is_empty() {
            return Err(format!("The pole report evaluation failed: {refused:?}").into());
        }
        print!("pole-report-{degree}\t{}", stats.averaged_poles.len());
        for report in stats.averaged_poles {
            print!("\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{}", report.face, report.point.x, report.point.y, report.point.z,
                u8::from(!report.reason.is_empty()));
        }
        println!();
    }
    Ok(())
}
