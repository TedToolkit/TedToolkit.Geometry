// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore_record::Vec3;
use solidcore_record::brep::{
    Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell,
    Surface, VERSION, Vertex,
};
use solidcore_tess::{DisplayGuide, DisplayGuidePoint, GuidedMesh, MeshTolerance, mesh_with_guides};

const CORNERS: [[f64; 2]; 4] = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
const KNOTS: [f64; 4] = [-3., -3., 5., 5.];
const STATION: f64 = 1.28;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn body(hinge: bool, bend: f64) -> Brep {
    let mut vertices = vec![[0., 0., 0.], [1., 0., 0.], [1., 1., bend], [0., 1., 0.]];
    let mut end = vec![[0, 1], [1, 2], [2, 3], [3, 0]];
    let mut face_edges = vec![[0, 1, 2, 3]];
    let mut controls = vec![[0, 3, 1, 2]];
    if hinge {
        vertices.extend([[1., 0., 1.], [1., 1., 1.]]);
        end.extend([[1, 4], [4, 5], [5, 2]]);
        face_edges.push([4, 5, 6, 1]);
        controls.push([1, 2, 4, 5]);
    }
    let mut edges: Vec<_> = end.iter().map(|&[a, b]| Edge {
        curve: Curve::Spline { knots: KNOTS.to_vec(), points: vec![vertices[a as usize], vertices[b as usize]] },
        nurbs: None, interval: [-3., 5.], vertices: [a, b], tolerance: 0., uses: vec![],
    }).collect();
    let faces = face_edges.into_iter().enumerate().map(|(face, slots)| {
        let [a, b, c, d] = controls[face].map(|i| vertices[i]);
        let trims = slots.into_iter().enumerate().map(|(side, edge)| {
            let forward = face == 0 || side != 3;
            let mut points = [CORNERS[side], CORNERS[(side + 1) % 4]];
            if !forward { points.reverse(); }
            edges[edge as usize].uses.push(EdgeUseRef { face: face as u32, r#loop: 0, position: side as u32, upper: !forward });
            OrientedEdge { edge, forward, pcurve: Curve2::Spline { knots: KNOTS.to_vec(), points: points.to_vec() } }
        }).collect();
        Face {
            surface: Surface::Spline {
                u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
                points: vec![vec![a, b], vec![c, d]],
            },
            nurbs: None, domain: [[0., 1.]; 2], loops: vec![Loop::Edges { edges: trims }],
        }
    }).collect::<Vec<_>>();
    Brep { version: VERSION, tolerance: 1e-6, regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces {
            faces: (0..faces.len() as u32).map(|face| OrientedFace { face, forward: true }).collect(), wires: vec![],
        }],
        faces, edges, vertices: vertices.into_iter().map(|point| Vertex { point, tolerance: 0. }).collect(),
    }
}

fn edge(edge: u32, parameter: f64) -> DisplayGuidePoint {
    DisplayGuidePoint::Edge { edge, parameter }
}

fn chart(u: f64, v: f64) -> DisplayGuidePoint {
    DisplayGuidePoint::Surface([u, v])
}

fn guide(face: u32, points: Vec<DisplayGuidePoint>) -> DisplayGuide {
    DisplayGuide { face, points }
}

fn xyz(p: Vec3) -> [f64; 3] { [p.x, p.y, p.z] }

fn measure(mesh: &GuidedMesh, guides: &[DisplayGuide], face_count: usize) -> ([f64; 2], bool) {
    let mut areas = [0.; 2];
    let mut sides = vec![Vec::new(); face_count];
    for (i, &[a, b, c]) in mesh.mesh.triangles.iter().enumerate() {
        let [a, b, c] = [a, b, c].map(|id| mesh.mesh.positions[id as usize]);
        let face = mesh.mesh.tri_face[i] as usize;
        let [x, y, z] = xyz(b - a);
        let [u, v, w] = xyz(c - a);
        areas[face] += 0.5 * ((y * w - z * v).powi(2) + (z * u - x * w).powi(2) + (x * v - y * u).powi(2)).sqrt();
        sides[face].extend([[a, b], [b, c], [c, a]]);
    }
    let embedded = mesh.guides.iter().zip(guides).all(|(path, guide)| path.windows(2).all(|p| {
        sides[guide.face as usize].iter().any(|side| side == &[p[0], p[1]] || side == &[p[1], p[0]])
    }));
    (areas, embedded)
}

fn shared_edge() {
    let body = body(true, 0.);
    let guides = [
        guide(0, vec![edge(3, 1.), edge(1, STATION)]),
        guide(1, vec![edge(1, STATION), chart(0.62, 0.68), edge(5, 3.)]),
        guide(0, vec![edge(0, 1.), edge(2, 1.)]),
    ];
    let result = mesh_with_guides(&body, &MeshTolerance::chord(0.2), 2., &guides).expect("two guided faces with a shared station");
    let (areas, embedded) = measure(&result, &guides, body.faces.len());
    let join = *result.guides[0].last().unwrap();
    let station_count = result.mesh.edges[1].iter().filter(|&&p| p == join).count();
    let crossing = result.guides[0].iter().any(|p| result.guides[2].contains(p));
    row("shared", areas.into_iter().chain([f64::from(embedded), f64::from(join == result.guides[1][0]),
        station_count as f64, f64::from(crossing)]).chain(xyz(join)));
    row("shared-guide-endpoints", result.guides.iter().flat_map(|p| [p[0], *p.last().unwrap()].into_iter().flat_map(xyz)));

    let refuses = |value| mesh_with_guides(&body, &MeshTolerance::chord(0.2), 2., &[value]).is_err();
    let mut rational = body.clone();
    let Loop::Edges { edges } = &mut rational.faces[0].loops[0] else { unreachable!() };
    edges[0].pcurve = Curve2::RationalSpline { knots: KNOTS.to_vec(), homogeneous: vec![[0., 0., 1.], [1., 0., 1.]] };
    row("refusals", [
        refuses(guide(0, vec![chart(0., 0.5), chart(0.7, 0.4)])),
        refuses(guide(0, vec![edge(5, STATION), chart(0.7, 0.4)])),
        refuses(guide(0, vec![edge(1, 5.5), chart(0.7, 0.4)])),
        refuses(guide(0, vec![chart(0.5, 0.5), chart(0.5, 0.5)])),
        mesh_with_guides(&rational, &MeshTolerance::chord(0.2), 2., &[]).is_err(),
    ].map(f64::from));

    let unmarked = mesh_with_guides(&body, &MeshTolerance::chord(0.2), 2., &[]).expect("zero guide paths");
    let (areas, _) = measure(&unmarked, &[], body.faces.len());
    row("no-guides", areas.into_iter().chain([unmarked.guides.len() as f64]));
}

fn curved() {
    let body = body(false, 0.4);
    let guides = [guide(0, vec![edge(0, -1.), chart(0.625, 0.5), edge(2, -1.)])];
    let result = mesh_with_guides(&body, &MeshTolerance::chord(0.2), 2., &guides).expect("bilinear guided surface");
    let (_, embedded) = measure(&result, &guides, 1);
    let point = Vec3::new(0.625, 0.5, 0.125);
    row("curved", [f64::from(embedded), f64::from(result.guides[0].contains(&point))]
        .into_iter().chain(xyz(result.guides[0][0])).chain(xyz(*result.guides[0].last().unwrap())));
}

fn main() {
    shared_edge();
    curved();
}
