use solidcore::{Vec3, eval::{Curve, Frame, Surface}, hlr::{
    Options, Placement, Source, View, Visibility, hidden_lines, prepare,
    body::{Brep, Edge, Face, Loop, OrientedEdge, Vertex},
}};

use super::projected_track_cuts::rectangle;

pub(super) fn run() {
    let line = |a, b| Edge { curve: Curve::Line { start: a, end: b }, nurbs: None, interval: [0., 1.] };
    let narrow = twisted([[5.11, 0., 0.], [5.12, 0., 0.02], [5.32, 1., 0.], [5.31, 1., 0.02]]);
    // A straight track crosses the narrow left part of the box, outside the actual footprint.
    capture("screen-box", &[narrow.clone()], line([0., 0.95, 2.], [5.2, 0.95, 2.]), false);
    capture("in-front", &[narrow], line([0., 0.95, -2.], [5.2, 0.95, -2.]), false);
    let broad = twisted([[0., 0., 1e-4], [10., 0., -1e-4], [10., 1., 1e-4], [0., 1., -1e-4]]);
    // Native regression: the screen chord is straight while the spatial track dips behind the box.
    let z = [0.0035625, 0.0035625 - 0.3125, 20. - 0.625 + 0.0035625];
    capture("depth-dip", &[broad], Edge {
        curve: Curve::Spline { knots: vec![0., 0., 0., 1., 1., 1.], points: vec![[0., 0.5, z[0]], [5., 0.5, z[1]], [10., 0.5, z[2]]] },
        nurbs: None, interval: [0., 1.],
    }, true);
    let tip = twisted([[99.997, -0.02, 5.], [100.002, -0.02, 5.0004], [100.002, 0.02, 5.], [99.997, 0.02, 5.0004]]);
    capture("folded-arc", &[tip], Edge {
        curve: Curve::Circle { frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 0., 1.] }, radius: 100. },
        nurbs: None, interval: [-0.011, 0.3817],
    }, true);
    let patch = twisted([[1., 0., 0.], [4., 0., 0.2], [4., 1., 0.], [1., 1., 0.2]]);
    capture("definite-priority", &[patch, rectangle(1., 0., 3., 1.)], line([0., 0.5, 2.], [5., 0.5, 2.]), false);
}

fn capture(name: &str, targets: &[Brep], track: Edge, above: bool) {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let view = View { x, y: if above { y } else { -y }, d: if above { -z } else { z } };
    let opts = Options::default();
    let mut anchor = rectangle(150., 150., 1., 1.);
    let wire = anchor.edges.len();
    anchor.edges.push(track);
    let defs: Vec<_> = std::iter::once(&anchor).chain(targets.iter()).map(|body| prepare(body, &opts).unwrap()).collect();
    let scene: Vec<_> = (0..defs.len()).map(|body| Placement { body, rotation: [x, y, z], translation: Vec3::ZERO }).collect();
    let output = hidden_lines(&defs, &scene, &view, &opts, &|| false).unwrap();
    assert_eq!(output.unsupported.len(), 1, "{name}");
    let line = output.lines.iter().find(|line| line.placement == 0 &&
        matches!(line.source, Source::Edge { edge, .. } if edge == wire)).unwrap();
    super::row(&format!("projected-shadow-{name}"), [line.pieces.len() as f64].into_iter().chain(
        line.pieces.iter().flat_map(|piece| [piece.t[0], piece.t[1], match piece.visibility {
            Visibility::Visible => 0., Visibility::Hidden => 1., Visibility::Uncertain => 2.,
        }])));
}

fn twisted(p: [[f64; 3]; 4]) -> Brep {
    Brep {
        vertices: p.into_iter().map(|point| Vertex { point }).collect(),
        edges: (0..4).map(|i| Edge {
            curve: Curve::Line { start: p[i], end: p[(i + 1) % 4] }, nurbs: None, interval: [0., 1.],
        }).collect(),
        faces: vec![Face {
            surface: Surface::Spline { u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
                points: vec![vec![p[0], p[3]], vec![p[1], p[2]]] },
            nurbs: None, domain: [[0., 1.]; 2],
            loops: vec![Loop::Edges { edges: (0..4).map(|edge| OrientedEdge { edge, forward: true }).collect() }],
        }],
    }
}
