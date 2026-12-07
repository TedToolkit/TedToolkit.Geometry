use solidcore::{Vec3, eval::{Curve, Frame, Surface}, hlr::{
    Options, Placement, Source, View, Visibility, hidden_lines, prepare,
    body::{Brep, Edge, Face, Loop, OrientedEdge, Vertex},
}};

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let origin = Vec3::new(0., 0., 0.);
    let view = View { x, y, d: z };
    let opts = Options::default();
    let place = |body| Placement { body, rotation: [x, y, z], translation: origin };
    let line = |a, b| Edge { curve: Curve::Line { start: a, end: b }, nurbs: None, interval: [0., 1.] };
    let a = [1000., 0., 0.];
    let b = [1000. * 0.2_f64.cos(), 1000. * 0.2_f64.sin(), 0.];
    let arc = Edge { curve: Curve::Circle { frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] },
        radius: 1000. }, nurbs: None, interval: [0., 0.2] };
    let offset = |p: [f64; 3]| [p[0] + 0.1_f64.cos(), p[1] + 0.1_f64.sin(), 3.];
    let bow = vec![[-1., -1., 0.], [1., 1., 1.], [-1., 1., 2.], [1., -1., 3.]];
    // HLR needs a bounded face. Keep the anchor body away from all test tracks on screen.
    let anchor = rectangle(2000., 2000., 1., 1.);
    let baseline = hidden_lines(&[prepare(&anchor, &opts).unwrap()], &[place(0)], &view, &opts, &|| false).unwrap();
    for (name, curves) in [
        ("cross", vec![line([-2., 0., 0.], [2., 0., 0.]), line([0., -3., 5.], [0., 1., 5.])]),
        ("overlap", vec![line([-2., 0., 0.], [2., 0., 0.]), line([3., 0., 5.], [-1., 0., 5.])]),
        ("near-chords", vec![arc, line(offset(a), offset(b))]),
        ("self", vec![Edge { curve: Curve::Polyline { points: bow }, nurbs: None, interval: [0., 3.] }]),
        ("disjoint", vec![line([-2., 0., 0.], [2., 0., 0.]), line([0., 1., 1.], [0., 3., 1.])]),
    ] {
        let mut body = anchor.clone();
        body.edges.extend(curves);
        let definition = prepare(&body, &opts).unwrap();
        let drawing = hidden_lines(&[definition], &[place(0)], &view, &opts, &|| false).unwrap();
        super::row(&format!("projected-track-{name}"), [(drawing.stats.crossings - baseline.stats.crossings) as f64]);
    }

    let mut body = anchor;
    let wire_id = body.edges.len();
    body.edges.push(line([-1., 0.5, 2.], [3., 0.5, 2.]));
    let wire = prepare(&body, &opts).unwrap();
    let block = prepare(&rectangle(0., 0., 2., 1.), &opts).unwrap();
    let drawing = hidden_lines(&[wire, block], &[place(0), place(1)], &view, &opts, &|| false).unwrap();
    let track = drawing.lines.iter().find(|line| line.placement == 0 && matches!(line.source, Source::Edge { edge, .. } if edge == wire_id)).unwrap();
    super::row("projected-track-wire-around-rectangle", [track.pieces.len() as f64].into_iter().chain(
        track.pieces.iter().flat_map(|piece| [piece.t[0], piece.t[1], f64::from(piece.visibility == Visibility::Hidden)])));
}

pub(super) fn rectangle(x: f64, y: f64, width: f64, height: f64) -> Brep {
    let p = [[x, y, 0.], [x + width, y, 0.], [x + width, y + height, 0.], [x, y + height, 0.]];
    Brep {
        vertices: p.into_iter().map(|point| Vertex { point }).collect(),
        edges: (0..4).map(|i| Edge {
            curve: Curve::Line { start: p[i], end: p[(i + 1) % 4] }, nurbs: None, interval: [0., 1.],
        }).collect(),
        faces: vec![Face {
            surface: Surface::Plane { origin: p[0], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] },
            nurbs: None, domain: [[0., width], [0., height]],
            loops: vec![Loop::Edges { edges: (0..4).map(|edge| OrientedEdge { edge, forward: true }).collect() }],
        }],
    }
}
