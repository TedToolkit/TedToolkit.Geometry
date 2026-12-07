use solidcore::Kernel;
use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, VERSION, Vertex};

use super::{observe, row};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let (template, _) = solidcore_ops::make_cylinder([0.; 3], 2., 8.)?.to_record()?;
    let mut k = Kernel::default();
    for (name, levels) in [
        ("band", &[(1., true), (5., false)][..]),
        ("reordered", &[(5., false), (1., true)]),
        ("reversed", &[(1., false), (5., true)]),
        ("same-winding", &[(1., true), (5., true)]),
        ("two-bands", &[(6., true), (3., false), (7., false), (1., true)]),
        ("unpaired", &[(1., true)]),
        ("same-station", &[(1., true), (1., false)]),
        ("swapped", &[(1., true), (5., false)]),
        ("band-hole", &[(1., true), (5., false)]),
    ] {
        let mut record = make_band(&template, Some(levels));
        if name == "band-hole" {
            add_hole(&mut record);
        }
        println!("{name}-record\t{}", serde_json::to_string(&record)?);
        row(name, observe(&mut k, &record, true, name == "swapped")?);
    }
    for (name, base, top) in [("lower-pole", 0., 2.), ("upper-pole", 2., 0.)] {
        let cone = solidcore::primitive::api_primitives::create_cone(&mut k, solidcore::Point3::ZERO, base, top, 8.)?;
        let (template, _) = solidcore_ops::Body::from_kernel(cone).to_record()?;
        let mut record = make_band(&template, None);
        println!("{name}-record\t{}", serde_json::to_string(&record)?);
        row(name, observe(&mut k, &record, true, false)?);
        let vertex = record.vertices.len() as u32;
        let z = if base == 0. { 0. } else { 8. };
        record.vertices.push(Vertex { point: [0., 0., z], tolerance: record.tolerance });
        record.faces[0].loops.push(Loop::Vertex { vertex });
        println!("{name}-point-record\t{}", serde_json::to_string(&record)?);
        row(&format!("{name}-point"), observe(&mut k, &record, true, false)?);
    }
    for (name, amplitude) in [("segmented-rims", 0.), ("winding-rims", 2.5)] {
        let mut record = make_band(&template, Some(&[]));
        add_winding_rim(&mut record, 1., amplitude, true);
        add_winding_rim(&mut record, 3., amplitude, false);
        println!("{name}-record\t{}", serde_json::to_string(&record)?);
        row(name, observe(&mut k, &record, true, false)?);
    }
    Ok(())
}

fn make_band(template: &Brep, levels: Option<&[(f64, bool)]>) -> Brep {
    let mut wall = template.faces.iter().find(|face| matches!(face.surface, Surface::Cylinder { .. } | Surface::Cone { .. }))
        .expect("periodic wall").clone();
    let Loop::Edges { edges: uses } = &wall.loops[0] else { panic!("wall trims"); };
    let reference = uses.iter().find(|entry| {
        let edge = &template.edges[entry.edge as usize];
        edge.vertices[0] == edge.vertices[1]
    }).expect("closed rim");
    let source = &template.edges[reference.edge as usize];
    let mut edges = Vec::new();
    let mut vertices = Vec::new();
    let mut loops = Vec::new();
    for level in levels.map_or_else(|| vec![None], |levels| levels.iter().copied().map(Some).collect()) {
        let mut edge = source.clone();
        let mut occurrence = reference.clone();
        let index = edges.len() as u32;
        let mut vertex = template.vertices[source.vertices[0] as usize].clone();
        if let Some((z, forward)) = level {
            set_height(&mut edge.curve, z);
            if let Some(form) = &mut edge.nurbs {
                set_height(form, z);
            }
            occurrence.forward = forward;
            let Curve2::Spline { points, .. } = &mut occurrence.pcurve else { panic!("linear rim trim"); };
            for point in points {
                point[1] = z;
            }
            vertex.point[2] = z;
        }
        edge.vertices = [index, index];
        edge.uses = vec![EdgeUseRef { face: 0, r#loop: index, position: 0, upper: !occurrence.forward }];
        occurrence.edge = index;
        edges.push(edge);
        vertices.push(vertex);
        loops.push(Loop::Edges { edges: vec![occurrence] });
    }
    wall.loops = loops;
    Brep { version: VERSION, tolerance: template.tolerance, vertices, edges,
           regions: vec![Region { shells: vec![0], void: false }],
           shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
           faces: vec![wall] }
}

fn add_hole(record: &mut Brep) {
    let u = std::f64::consts::PI;
    let uv = [[u, 2.], [u, 3.], [2. * u, 3.], [2. * u, 2.]];
    let points = [[0., 2., 2.], [0., 2., 3.], [-2., 0., 3.], [-2., 0., 2.]];
    let first_vertex = record.vertices.len() as u32;
    let loop_index = record.faces[0].loops.len() as u32;
    record.vertices.extend(points.into_iter().map(|point| Vertex { point, tolerance: record.tolerance }));
    let mut uses = Vec::new();
    for (i, a) in points.into_iter().enumerate() {
        let j = (i + 1) % points.len();
        let b = points[j];
        let curve = if a[2] == b[2] {
            let w = std::f64::consts::FRAC_1_SQRT_2;
            let lift = |p: [f64; 3], weight: f64| [p[0] * weight, p[1] * weight, p[2] * weight, weight];
            Curve::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.],
                homogeneous: vec![lift(a, 1.), lift([-2., 2., a[2]], w), lift(b, 1.)] }
        } else {
            Curve::Line { start: a, end: b }
        };
        let edge = record.edges.len() as u32;
        record.edges.push(Edge { curve, nurbs: None, interval: [0., 1.],
            vertices: [first_vertex + i as u32, first_vertex + j as u32], tolerance: record.tolerance,
            uses: vec![EdgeUseRef { face: 0, r#loop: loop_index, position: i as u32, upper: false }] });
        uses.push(OrientedEdge { edge, forward: true, pcurve: Curve2::Spline {
            knots: vec![0., 0., 1., 1.], points: vec![uv[i], uv[j]] } });
    }
    record.faces[0].loops.push(Loop::Edges { edges: uses });
}

fn add_winding_rim(record: &mut Brep, height: f64, amplitude: f64, forward: bool) {
    let axes = [[2., 0.], [0., 2.], [-2., 0.], [0., -2.]];
    let loop_index = record.faces[0].loops.len() as u32;
    let z = [height, height + amplitude, height, height + amplitude];
    let mut vertex_ids = [None; 4];
    let mut uses = Vec::new();
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let quarter = std::f64::consts::PI;
    let knots = vec![0., 0., 0., 0., 1., 1., 1., 1.];
    for position in 0..4 {
        let i = if forward { position } else { 3 - position };
        let j = (i + 1) % 4;
        let vertices = [i, j].map(|index| *vertex_ids[index].get_or_insert_with(|| {
            let id = record.vertices.len() as u32;
            record.vertices.push(Vertex { point: [axes[index][0], axes[index][1], z[index]], tolerance: record.tolerance });
            id
        }));
        let xy = [axes[i], [w * (axes[i][0] + axes[j][0]), w * (axes[i][1] + axes[j][1])], axes[j]];
        let weights = [1., w, 1.];
        let mut space = Vec::new();
        let mut parameter = Vec::new();
        for m in 0usize..4 {
            let r = m as f64 / 3.;
            let (a, b) = (m.min(2), m.saturating_sub(1));
            let (left, right) = ((1. - r) * weights[a], r * weights[b]);
            let weight = left + right;
            // Multiply the linear height and chart coordinate by the quadratic circle weight.
            // Elevating the two circle numerators to degree three preserves the exact lift.
            let zw = left * z[i] + right * z[j];
            let uw = (left * i as f64 + right * (i + 1) as f64) * quarter;
            space.push([(1. - r) * xy[a][0] + r * xy[b][0],
                        (1. - r) * xy[a][1] + r * xy[b][1], zw, weight]);
            parameter.push([uw, zw, weight]);
        }
        let edge = record.edges.len() as u32;
        record.edges.push(Edge {
            curve: Curve::RationalSpline { knots: knots.clone(), homogeneous: space },
            nurbs: None, interval: [0., 1.], vertices, tolerance: record.tolerance,
            uses: vec![EdgeUseRef { face: 0, r#loop: loop_index, position: position as u32, upper: !forward }],
        });
        uses.push(OrientedEdge { edge, forward, pcurve: Curve2::RationalSpline { knots: knots.clone(), homogeneous: parameter } });
    }
    record.faces[0].loops.push(Loop::Edges { edges: uses });
}

fn set_height(curve: &mut Curve, z: f64) {
    match curve {
        Curve::Circle { frame, .. } => frame.origin[2] = z,
        Curve::Spline { points, .. } => points.iter_mut().for_each(|p| p[2] = z),
        Curve::RationalSpline { homogeneous, .. } => homogeneous.iter_mut().for_each(|p| p[2] = z * p[3]),
        _ => panic!("circular rim"),
    }
}
