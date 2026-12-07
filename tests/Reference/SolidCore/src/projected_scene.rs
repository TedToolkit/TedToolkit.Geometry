use solidcore::{Vec3, hlr::{Options, Placement, Source, View, Visibility, body::Brep, hidden_lines, prepare},
    prism::profile::Seg2};
use solidcore_ops::{make_box, make_sphere};

use super::{projected_track_cuts::rectangle, projected_visibility::drawing_body};

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let place = |body, translation| Placement { body, rotation: [x, y, z], translation };
    let axial = View { x, y: -y, d: z };
    let diagonal = Vec3::new(1., 1., 1.) / 3_f64.sqrt();
    let right = Vec3::new(1., -1., 0.) / 2_f64.sqrt();
    let tilted = View { x: right, y: right.cross(diagonal), d: diagonal };
    let (cube, _) = make_box([0.; 3], [4., 3., 2.]).unwrap().to_record().unwrap();
    let (sphere, _) = make_sphere([0.; 3], 2.).unwrap().to_record().unwrap();
    capture("box", &[drawing_body(cube)], &[place(0, Vec3::ZERO)], &tilted);
    capture("sphere", &[drawing_body(sphere)], &[place(0, Vec3::new(3., -1., 2.))], &axial);
    capture("placements", &[rectangle(0., 0., 4., 2.)], &[
        place(0, Vec3::ZERO),
        Placement { body: 0, rotation: [y, -x, z], translation: Vec3::new(3., -1., 2.) },
    ], &axial);
    coverage("same-depth", &[rectangle(0., 0., 4., 2.)],
        &[place(0, Vec3::ZERO), place(0, Vec3::ZERO)], &axial);
    coverage("behind", &[rectangle(0., 0., 4., 2.)],
        &[place(0, Vec3::ZERO), place(0, Vec3::new(0., 0., 2.))], &axial);
    coverage("hidden-duplicates", &[rectangle(-1., -1., 6., 4.), rectangle(0., 0., 4., 2.)],
        &[place(0, Vec3::ZERO), place(1, Vec3::new(0., 0., 2.)), place(1, Vec3::new(0., 0., 2.))], &axial);
    coverage("gap", &[rectangle(0., 0., 1., 1.), rectangle(0., 0., 3., 1.)],
        &[place(0, Vec3::ZERO), place(0, Vec3::new(2., 0., 0.)), place(1, Vec3::ZERO)], &axial);
    coverage("tiled", &[rectangle(0., 0., 1.5, 1.), rectangle(0., 0., 3., 1.)],
        &[place(0, Vec3::ZERO), place(0, Vec3::new(1.5, 0., 0.)), place(1, Vec3::ZERO)], &axial);
    let (ball, _) = make_sphere([0.; 3], 2.).unwrap().to_record().unwrap();
    coverage("curved", &[drawing_body(ball)], &[place(0, Vec3::ZERO), place(0, Vec3::ZERO)], &axial);
}

fn coverage(name: &str, bodies: &[Brep], scene: &[Placement], view: &View) {
    let options = Options::default();
    let defs: Vec<_> = bodies.iter().map(|body| prepare(body, &options).unwrap()).collect();
    let result = hidden_lines(&defs, scene, view, &options, &|| false).unwrap();
    let mut row = vec![result.lines.len() as f64, result.stats.covered_pieces as f64];
    for i in 0..scene.len() {
        for state in [Visibility::Visible, Visibility::Hidden, Visibility::Uncertain] {
            let pieces = result.lines.iter().filter(|line| line.placement == i)
                .flat_map(|line| &line.pieces).filter(|piece| piece.visibility == state);
            let (count, covered) = pieces.fold((0, 0), |(n, c), piece| (n + 1, c + usize::from(piece.covered)));
            row.extend([count as f64, covered as f64]);
        }
    }
    super::row(&format!("projected-coverage-{name}"), row);
}

fn capture(name: &str, bodies: &[Brep], scene: &[Placement], view: &View) {
    let options = Options::default();
    let defs: Vec<_> = bodies.iter().map(|body| prepare(body, &options).unwrap()).collect();
    let result = hidden_lines(&defs, scene, view, &options, &|| false).unwrap();
    let mut row = vec![view.x.x, view.x.y, view.x.z, view.y.x, view.y.y, view.y.z,
        result.lines.len() as f64, result.unsupported.len() as f64];
    for line in result.lines {
        let (source, tangent) = match line.source {
            Source::Edge { tangent, .. } => (0., f64::from(tangent)),
            Source::Silhouette { .. } => (1., 0.),
        };
        row.extend([line.placement as f64, source, tangent, line.pieces.len() as f64]);
        for p in line.pieces {
            let geometry = match p.geometry.as_slice() {
                [Seg2::Line { a, b }] => [1., a.x, a.y, b.x, b.y],
                _ => [2., 0., 0., 0., 0.],
            };
            let state = match p.visibility {
                Visibility::Visible => 0.,
                Visibility::Hidden => 1.,
                Visibility::Uncertain => 2.,
            };
            row.extend([p.t[0], p.t[1], state]);
            row.extend(geometry);
        }
    }
    super::row(&format!("projected-scene-{name}"), row);
}
