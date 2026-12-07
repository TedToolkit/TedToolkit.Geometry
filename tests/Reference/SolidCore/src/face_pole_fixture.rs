use solidcore_record::brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge,
    OrientedFace, Region, Shell, Surface, VERSION, Vertex};

pub(super) fn fixture(case: usize) -> Brep {
    let (corners, domain) = match case {
        0 => (vec![[0., 0.5], [0.8, 0.2], [0.8, 0.8]], [[0., 0.8], [0.2, 0.8]]),
        1 => (rectangle(0.65, 0.9), [[0.65, 0.9], [0.2, 0.8]]),
        2 | 5 => (rectangle(0.4, 0.8), [[0.4, 0.8], [0.2, 0.8]]),
        3 => (rectangle(0.5, 0.8), [[0.5, 0.8], [0.2, 0.8]]),
        _ => (rectangle(0.1, 0.9), [[0.1, 0.9], [0.2, 0.8]]),
    };
    let epsilon = 4e-9;
    let controls = if case == 4 {
        let middle = 0.25 * (1. + epsilon);
        [[[0., -epsilon / 2., 0.], [0., epsilon / 2., 0.]], [[0.5, -middle, 0.], [0.5, middle, 0.]],
            [[1., -0.5, 0.], [1., 0.5, 0.]]]
    } else {
        [[[0.; 3]; 2], [[-0.5, -0.25, 0.], [-0.5, 0.25, 0.]], [[1., -0.5, 0.], [1., 0.5, 0.]]]
    };
    let lift = |[u, v]: [f64; 2]| if case == 4 {
        [u, (epsilon + (1. - epsilon) * u) * (v - 0.5), 0.]
    } else { [u * (2. * u - 1.), u * (v - 0.5), 0.] };
    let mut boundary = vec![corners];
    if case == 5 {
        boundary.push(vec![[0.47, 0.4], [0.47, 0.6], [0.54, 0.6], [0.54, 0.4]]);
    }
    let mut vertices = Vec::new();
    let mut edges = Vec::new();
    let mut loops = Vec::new();
    for (loop_index, corners) in boundary.into_iter().enumerate() {
        let first = vertices.len() as u32;
        vertices.extend(corners.iter().copied().map(|uv| Vertex { point: lift(uv), tolerance: 1e-7 }));
        let mut uses = Vec::new();
        for i in 0..corners.len() {
            let j = (i + 1) % corners.len();
            let [a, b] = [corners[i], corners[j]];
            let [start, end, middle] = [lift(a), lift(b), lift([(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5])];
            let control = std::array::from_fn(|axis| 2. * middle[axis] - (start[axis] + end[axis]) * 0.5);
            let curve = Curve::Spline { knots: vec![0., 0., 0., 1., 1., 1.], points: vec![start, control, end] };
            uses.push(OrientedEdge { edge: edges.len() as u32, forward: true,
                pcurve: Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![a, b] } });
            edges.push(Edge { curve, nurbs: None, interval: [0., 1.], vertices: [first + i as u32, first + j as u32],
                tolerance: 1e-7, uses: vec![EdgeUseRef { face: 0, r#loop: loop_index as u32, position: i as u32, upper: false }] });
        }
        loops.push(Loop::Edges { edges: uses });
    }
    let surface = Surface::Spline { u_knots: vec![0., 0., 0., 1., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        points: controls.map(Vec::from).to_vec() };
    Brep { version: VERSION, tolerance: 1e-7, vertices, edges,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        faces: vec![Face { loops, nurbs: None, domain, surface }] }
}

fn rectangle(u0: f64, u1: f64) -> Vec<[f64; 2]> {
    vec![[u0, 0.2], [u1, 0.2], [u1, 0.8], [u0, 0.8]]
}
