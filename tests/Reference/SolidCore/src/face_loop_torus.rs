use solidcore::Kernel;
use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, VERSION, Vertex};

use super::{observe, row};

type Rim = (bool, f64, bool);

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let (template, _) = solidcore_ops::make_torus([0.; 3], 6., 2.)?.to_record()?;
    let mut k = Kernel::default();
    let cases: &[(&str, &[Rim])] = &[
        ("u-band", &[(true, 0.25, true), (true, 0.75, false)]),
        ("u-wrap", &[(true, 0.25, false), (true, 0.75, true)]),
        ("u-reordered", &[(true, 0.75, true), (true, 0.25, false)]),
        ("u-all-forward", &[(true, 0.25, true), (true, 0.75, true)]),
        ("u-all-backward", &[(true, 0.25, false), (true, 0.75, false)]),
        ("u-single-forward", &[(true, 0.25, true)]),
        ("u-single-backward", &[(true, 0.25, false)]),
        ("u-many", &[(true, 0.625, false), (true, 0.875, true), (true, 0.125, false), (true, 0.375, true)]),
        ("u-conflicting-entries", &[(true, 0.125, true), (true, 0.375, true), (true, 0.625, false), (true, 0.875, false)]),
        ("u-band-hole", &[(true, 0.25, true), (true, 0.75, false)]),
        ("u-wrap-hole-low", &[(true, 0.25, false), (true, 0.75, true)]),
        ("u-wrap-hole-high", &[(true, 0.25, false), (true, 0.75, true)]),
        ("u-backtracking", &[(true, 0.75, false)]),
        ("v-band", &[(false, 0.25, false), (false, 0.75, true)]),
        ("v-wrap", &[(false, 0.25, true), (false, 0.75, false)]),
        ("v-reordered", &[(false, 0.75, false), (false, 0.25, true)]),
        ("mixed-winding", &[(true, 0.25, true), (false, 0.75, true)]),
        ("seam-boundary", &[(true, 0.0, true), (true, 0.5, false)]),
        ("coincident-seam", &[(true, 0.0, true), (true, 1.0, false)]),
        ("u-swap", &[(true, 0.25, false), (true, 0.75, true)]),
    ];
    for &(name, rims) in cases {
        let mut record = make_face(&template, rims);
        let hole_v = match name {
            "u-band-hole" => Some([0.3125, 0.4375]),
            "u-wrap-hole-low" => Some([0.0625, 0.1875]),
            "u-wrap-hole-high" => Some([0.8125, 0.9375]),
            _ => None,
        };
        if let Some(v) = hole_v {
            add_hole(&mut record, [0.3125, 0.4375], v);
        }
        if name == "u-backtracking" {
            add_axis_path(&mut record, &[
                [0., 0.25], [0.25, 0.25], [0.4375, 0.25], [0.4375, 0.375], [0.3125, 0.375],
                [0.3125, 0.5], [0.5, 0.5], [0.5, 0.25], [0.75, 0.25], [1., 0.25],
            ]);
        }
        println!("{name}-record\t{}", serde_json::to_string(&record)?);
        row(name, observe(&mut k, &record, true, name == "u-swap")?);
    }
    Ok(())
}

fn make_face(template: &Brep, rims: &[Rim]) -> Brep {
    let mut face = template.faces[0].clone();
    let form = face.nurbs.as_ref().expect("native full torus form");
    let mut edges = Vec::new();
    let mut vertices = Vec::new();
    face.loops.clear();
    for (axis_u, station, forward) in rims.iter().copied() {
        let (knots, controls) = iso(form, axis_u, station);
        let vertex = vertices.len() as u32;
        let point = std::array::from_fn(|i| controls[0][i] / controls[0][3]);
        vertices.push(Vertex { point, tolerance: template.tolerance });
        let index = edges.len() as u32;
        edges.push(Edge {
            curve: Curve::RationalSpline { knots: knots.clone(), homogeneous: controls },
            nurbs: None, interval: [0., 1.], vertices: [vertex, vertex], tolerance: template.tolerance,
            uses: vec![EdgeUseRef { face: 0, r#loop: index, position: 0, upper: !forward }],
        });
        let points = [0., 1.].map(|p| if axis_u { [p, station] } else { [station, p] });
        face.loops.push(Loop::Edges { edges: vec![OrientedEdge {
            edge: index, forward, pcurve: Curve2::Spline { knots: vec![0., 0., 1., 1.], points: points.to_vec() },
        }] });
    }
    Brep { version: VERSION, tolerance: template.tolerance, vertices, edges,
           regions: vec![Region { shells: vec![0], void: false }],
           shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
           faces: vec![face] }
}

fn iso(form: &Surface, axis_u: bool, station: f64) -> (&Vec<f64>, Vec<[f64; 4]>) {
    let Surface::RationalSpline { u_knots, v_knots, homogeneous } = form else {
        panic!("expected the native full torus form");
    };
    let knots = if axis_u { u_knots } else { v_knots };
    let span = ((4. * station) as usize).min(3);
    let local = 4. * station - span as f64;
    let controls = (0..9).map(|i| {
        let at = |j: usize| if axis_u { homogeneous[i][j] } else { homogeneous[j][i] };
        quadratic([0, 1, 2].map(|j| at(2 * span + j)), local)
    }).collect();
    (knots, controls)
}

fn quadratic([a, b, c]: [[f64; 4]; 3], t: f64) -> [f64; 4] {
    std::array::from_fn(|i| (1. - t).powi(2) * a[i] + 2. * t * (1. - t) * b[i] + t.powi(2) * c[i])
}

fn add_hole(record: &mut Brep, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2]) {
    add_axis_path(record, &[[u0, v0], [u0, v1], [u1, v1], [u1, v0], [u0, v0]]);
}

fn add_axis_path(record: &mut Brep, path: &[[f64; 2]]) {
    let form = record.faces[0].nurbs.as_ref().expect("native full torus form");
    let id = record.vertices.len() as u32;
    let loop_id = record.faces[0].loops.len() as u32;
    let mut uses = Vec::new();
    for (i, side) in path.windows(2).enumerate() {
        let j = (i + 1) % (path.len() - 1);
        let (a, b) = (side[0], side[1]);
        let along_u = a[1] == b[1];
        let axis = usize::from(!along_u);
        let (_, controls) = iso(form, along_u, a[1 - axis]);
        let span = ((4. * a[axis].min(b[axis])) as usize).min(3);
        let source = [0, 1, 2].map(|i| controls[2 * span + i]);
        let local = |p| 4. * p - span as f64;
        let first = quadratic(source, local(a[axis]));
        let last = quadratic(source, local(b[axis]));
        let middle = quadratic(source, local((a[axis] + b[axis]) * 0.5));
        let control = std::array::from_fn(|c| 2. * middle[c] - (first[c] + last[c]) * 0.5);
        let point = std::array::from_fn(|c| first[c] / first[3]);
        record.vertices.push(Vertex { point, tolerance: record.tolerance });
        let edge = record.edges.len() as u32;
        record.edges.push(Edge { curve: Curve::RationalSpline {
            knots: vec![0., 0., 0., 1., 1., 1.], homogeneous: vec![first, control, last],
        }, nurbs: None, interval: [0., 1.], vertices: [id + i as u32, id + j as u32], tolerance: record.tolerance,
            uses: vec![EdgeUseRef { face: 0, r#loop: loop_id, position: i as u32, upper: false }],
        });
        uses.push(OrientedEdge { edge, forward: true, pcurve: Curve2::Spline {
            knots: vec![0., 0., 1., 1.], points: vec![a, b],
        } });
    }
    record.faces[0].loops.push(Loop::Edges { edges: uses });
}
