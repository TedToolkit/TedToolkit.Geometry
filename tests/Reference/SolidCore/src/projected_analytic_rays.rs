use solidcore::{Vec3, eval::Curve, hlr::{Options, Placement, Source, View, Visibility, hidden_lines, prepare,
    body::{Brep, Edge}}};
use solidcore_ops::{make_cone, make_cylinder, make_torus};

use super::{projected_track_cuts::rectangle, projected_visibility::drawing_body};

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let side = View { x: y, y: z, d: -x };
    let above = View { x, y, d: -z };
    let cylinder = drawing_body(make_cylinder([0.; 3], 2., 5.).unwrap().to_record().unwrap().0);
    let cone = drawing_body(make_cone([0.; 3], 3., 1., 5.).unwrap().to_record().unwrap().0);
    let torus = drawing_body(make_torus([0.; 3], 5., 1.).unwrap().to_record().unwrap().0);
    let thin = drawing_body(make_torus([0.; 3], 100_000., 1.).unwrap().to_record().unwrap().0);
    for (name, body, view, start, end) in [
        ("cylinder-cross", &cylinder, &side, [-6., 0.4, 1.], [-6., 0.4, 3.]),
        ("cylinder-grazing", &cylinder, &side, [-6., 2., 1.], [-6., 2., 3.]),
        ("cylinder-miss", &cylinder, &side, [-6., 2.1, 1.], [-6., 2.1, 3.]),
        ("cone-flank", &cone, &side, [-6., 0.4, 1.], [-6., 0.4, 3.]),
        ("cone-beyond-trim", &cone, &side, [-6., 0.05, 8.], [-6., 0.05, 9.]),
        ("torus-hole", &torus, &above, [0.5, 0.2, -3.], [0.5, 0.6, -3.]),
        ("torus-tube", &torus, &above, [5.1, 0.2, -3.], [5.1, 0.6, -3.]),
        ("thin-torus", &thin, &above, [100_000.1, 0.2, -3.], [100_000.1, 0.6, -3.]),
    ] {
        capture(name, body, view, start, end);
    }
}

fn capture(name: &str, body: &Brep, view: &View, start: [f64; 3], end: [f64; 3]) {
    let options = Options::default();
    let mut probe = rectangle(1000., 1000., 1., 1.);
    let edge = probe.edges.len();
    probe.edges.push(Edge { curve: Curve::Line { start, end }, nurbs: None, interval: [0., 1.] });
    let defs = [prepare(body, &options).unwrap(), prepare(&probe, &options).unwrap()];
    let place = |body| Placement { body, rotation: [
        Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.),
    ], translation: Vec3::ZERO };
    let drawing = hidden_lines(&defs, &[place(0), place(1)], view, &options, &|| false).unwrap();
    let line = drawing.lines.iter().find(|line| line.placement == 1 &&
        matches!(line.source, Source::Edge { edge: id, .. } if id == edge)).unwrap();
    let row = [0.25, 0.5, 0.75].map(|t| {
        let piece = line.pieces.iter().find(|piece| piece.t[0] <= t && t <= piece.t[1]).unwrap();
        match piece.visibility { Visibility::Visible => 0., Visibility::Hidden => 1., Visibility::Uncertain => 2. }
    });
    super::row(&format!("projected-analytic-ray-{name}"), row);
}
