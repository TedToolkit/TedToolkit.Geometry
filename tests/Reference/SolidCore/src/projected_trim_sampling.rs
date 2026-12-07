use std::f64::consts::TAU;

use solidcore::{Vec3, eval::{Curve, Frame, Surface}, hlr::{
    HlrError, MAX_TRIM_SAMPLES, Options, Placement, Source, View, Visibility, hidden_lines, prepare,
    body::{Brep, Edge, Face, Loop, OrientedEdge, Vertex},
}};

use super::projected_track_cuts::rectangle;

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let place = |body| Placement { body, rotation: [x, y, z], translation: Vec3::ZERO };
    let view = View { x, y: -y, d: z };
    let disk = disk();
    let options = Options::default();
    let probes = [(9.98, 0.02), (7.08, 7.08), (4., 0.)].map(|(x, y)| {
        rectangle(x, y, 0.002, 0.002).moved([0., 0., 2.]).unwrap()
    });
    let scene = [place(0), place(1), place(2), place(3)];
    for (name, samples) in [("coarse", 1), ("default", options.trim_samples), ("fine", MAX_TRIM_SAMPLES)] {
        let options = Options { trim_samples: samples, ..options };
        let mut defs = vec![prepare(&disk, &options).unwrap()];
        defs.extend(probes.iter().map(|probe| prepare(probe, &options).unwrap()));
        let result = hidden_lines(&defs, &scene, &view, &options, &|| false).unwrap();
        let mut row = vec![samples as f64, defs[0].report.max_trim_chord];
        for p in 1..scene.len() {
            let wire = result.lines.iter().find(|line| {
                line.placement == p && matches!(line.source, Source::Edge { edge: 0, .. })
            }).unwrap();
            row.extend([wire.pieces.len() as f64, match wire.pieces[0].visibility {
                Visibility::Visible => 0., Visibility::Hidden => 1., Visibility::Uncertain => 2.,
            }]);
        }
        super::row(&format!("projected-trim-samples-{name}"), row);
    }
    super::row("projected-trim-samples-limits", [0, MAX_TRIM_SAMPLES + 1].map(|trim_samples| {
        f64::from(matches!(prepare(&disk, &Options { trim_samples, ..options }), Err(HlrError::Invalid("trim samples"))))
    }));
}

fn disk() -> Brep {
    let x_axis = [1., 0., 0.];
    let y_axis = [0., 1., 0.];
    Brep {
        vertices: vec![Vertex { point: [10., 0., 0.] }],
        edges: vec![Edge { curve: Curve::Circle { frame: Frame { origin: [0.; 3], x_axis, y_axis }, radius: 10. },
            nurbs: None, interval: [0., TAU] }],
        faces: vec![Face {
            surface: Surface::Plane { origin: [0.; 3], u_axis: x_axis, v_axis: y_axis },
            nurbs: None,
            domain: [[-14., 14.]; 2],
            loops: vec![Loop::Edges { edges: vec![OrientedEdge { edge: 0, forward: true }] }],
        }],
    }
}
