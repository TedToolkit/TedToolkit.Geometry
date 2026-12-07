use solidcore::{Vec3, eval::Curve, hlr::{
    Options, Placement, Source, View, Visibility, hidden_lines, prepare,
    body::{Brep, Edge, Loop, OrientedEdge},
}};
use solidcore_ops::make_sphere;
use solidcore_record::brep::Loop as RecordLoop;

use super::projected_track_cuts::rectangle;

pub(super) fn run() {
    let window = with_window();
    let (ball, _) = make_sphere([0.; 3], 2.).unwrap().to_record().unwrap();
    let sphere = drawing_body(ball);
    capture("rectangle", [-1., 0.5, 2.], [3., 0.5, 2.], &[rectangle(0., 0., 2., 1.)]);
    capture("window", [-1., 1., 2.], [5., 1., 2.], &[window]);
    capture("boundary", [-1., 0., 2.], [3., 0., 2.], &[rectangle(0., 0., 2., 1.)]);
    capture("near-depth", [-1., 0.5, 1e-7], [3., 0.5, 1e-7], &[rectangle(0., 0., 2., 1.)]);
    capture("hidden-beats-boundary", [-1., 0.5, 2.], [3., 0.5, 2.],
        &[rectangle(0., 0.5, 2., 1.), rectangle(0., 0., 2., 1.)]);
    capture("sphere", [-4., 0.5, 5.], [4., 0.5, 5.], &[sphere]);
}

pub(super) fn drawing_body(ball: solidcore_record::brep::Brep) -> Brep {
    Brep {
        vertices: ball.vertices.into_iter().map(|v| solidcore::hlr::body::Vertex { point: v.point }).collect(),
        edges: ball.edges.into_iter().map(|e| Edge {
            curve: solidcore_convert::curve(&e.curve).unwrap(),
            nurbs: e.nurbs.as_ref().map(solidcore_convert::curve).transpose().unwrap(),
            interval: e.interval,
        }).collect(),
        faces: ball.faces.into_iter().map(|f| solidcore::hlr::body::Face {
            surface: solidcore_convert::surface(&f.surface).unwrap(),
            nurbs: f.nurbs.as_ref().map(solidcore_convert::surface).transpose().unwrap(),
            domain: f.domain,
            loops: f.loops.into_iter().map(|l| match l {
                RecordLoop::Edges { edges } => Loop::Edges {
                    edges: edges.into_iter().map(|e| OrientedEdge { edge: e.edge, forward: e.forward }).collect(),
                },
                RecordLoop::Vertex { vertex } => Loop::Vertex { vertex },
            }).collect(),
        }).collect(),
    }
}

fn capture(name: &str, start: [f64; 3], end: [f64; 3], targets: &[Brep]) {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let view = View { x, y, d: z };
    let opts = Options::default();
    let mut anchor = rectangle(100., 100., 1., 1.);
    let wire = anchor.edges.len();
    anchor.edges.push(Edge { curve: Curve::Line { start, end }, nurbs: None, interval: [0., 1.] });
    let defs: Vec<_> = std::iter::once(&anchor).chain(targets.iter()).map(|b| prepare(b, &opts).unwrap()).collect();
    let scene: Vec<_> = (0..defs.len()).map(|body| Placement { body, rotation: [x, y, z], translation: Vec3::ZERO }).collect();
    let output = hidden_lines(&defs, &scene, &view, &opts, &|| false).unwrap();
    let line = output.lines.iter().find(|line| {
        line.placement == 0 && matches!(line.source, Source::Edge { edge, .. } if edge == wire)
    }).unwrap();
    super::row(&format!("projected-visibility-{name}"), [line.pieces.len() as f64].into_iter().chain(
        line.pieces.iter().flat_map(|p| [p.t[0], p.t[1], match p.visibility {
            Visibility::Visible => 0., Visibility::Hidden => 1., Visibility::Uncertain => 2.,
        }])));
}

fn with_window() -> Brep {
    let mut outer = rectangle(0., 0., 4., 2.);
    let mut inner = rectangle(1., 0.5, 2., 1.);
    outer.vertices.append(&mut inner.vertices);
    outer.edges.append(&mut inner.edges);
    outer.faces[0].loops.push(Loop::Edges {
        edges: (4..8).rev().map(|edge| OrientedEdge { edge, forward: false }).collect(),
    });
    outer
}
