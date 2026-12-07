use solidcore::Kernel;
use solidcore_convert::brep::to_record;
use solidcore_ops::hlr::{CurveAccuracy, Options, Placement, View, prepare, silhouettes};
use solidcore_record::{Vec3, brep::{Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Loop,
    OrientedEdge, OrientedFace, Region, Shell, Surface, VERSION, Vertex}};

#[allow(dead_code)]
#[path = "trimmed_face_silhouettes.rs"]
mod bowls;

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let view = View::new(Vec3::new(1., 2., 3.), y).unwrap();
    let mut kernel = Kernel::default();
    for (name, hole, remap, weighted) in [
        ("hole", true, false, false),
        ("full", false, false, false),
        ("weighted-chart", true, true, true),
    ] {
        let (mut body, _, _, _) = bowls::bowl_with_warp(&mut kernel, [0.08, 0.08, 0.92, 0.92], hole, remap, weighted).unwrap();
        let (record, _) = to_record(&mut kernel, &mut body).unwrap();
        capture(name, &record, &view);
        if name == "full" {
            capture("no-contour", &record, &View { x, y, d: z });
        }
    }

    // The projected normal vanishes on x² + y² = .36 for a view along X.
    let linear = [-1., -1. / 3., 1. / 3., 1.];
    let cubic = [-1., 1., -1., 1.];
    let square = [1., -1., 1.];
    let controls = linear.iter().enumerate().map(|(i, &x)| {
        square.iter().enumerate().map(|(j, &yy)| [x, j as f64 - 1., cubic[i] / 3. + x * (yy - 0.36)]).collect()
    }).collect();
    let body = rectangle(controls, 3, 2);
    capture("closed", &body, &View { x: y, y: z, d: x });
}

fn capture(name: &str, body: &Brep, view: &View) {
    let standard = Options::default();
    let enabled = Options { freeform: true, ..Options::default() };
    let def = prepare(body, &enabled).unwrap();
    let place = Placement {
        body: 0,
        translation: Vec3::new(0., 0., 0.),
        rotation: [Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)],
    };
    let omitted = silhouettes(&def, &place, view, &standard).unwrap();
    let found = silhouettes(&def, &place, view, &enabled).unwrap();
    let mut values = vec![
        view.x.x, view.x.y, view.x.z, view.y.x, view.y.y, view.y.z,
        omitted.len() as f64, found.len() as f64,
    ];
    for track in found {
        let CurveAccuracy::Sampled { max_sample_deviation_mm } = track.accuracy else {
            panic!("{name} must be sampled");
        };
        values.extend([track.face as f64, max_sample_deviation_mm]);
        let last = track.points.len() - 1;
        for i in 0..=48 {
            values.extend(track.points[i * last / 48]);
        }
    }
    super::row(&format!("freeform-silhouette-{name}"), values);
}

fn rectangle(points: Vec<Vec<[f64; 3]>>, u: usize, v: usize) -> Brep {
    let knots = |p| [vec![0.; p + 1], vec![1.; p + 1]].concat();
    let p = [points[0][0], points[u][0], points[u][v], points[0][v]];
    let sides = [
        (0..=u).map(|i| points[i][0]).collect::<Vec<_>>(),
        points[u].clone(),
        (0..=u).rev().map(|i| points[i][v]).collect(),
        points[0].iter().rev().copied().collect(),
    ];
    let uv = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
    Brep {
        version: VERSION,
        tolerance: 1e-6,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        vertices: p.into_iter().map(|point| Vertex { point, tolerance: 1e-6 }).collect(),
        edges: sides.into_iter().enumerate().map(|(i, points)| Edge {
            curve: Curve::Spline { knots: knots(points.len() - 1), points },
            nurbs: None, interval: [0., 1.], vertices: [i as u32, ((i + 1) % 4) as u32], tolerance: 1e-6,
            uses: vec![EdgeUseRef { face: 0, r#loop: 0, position: i as u32, upper: false }],
        }).collect(),
        faces: vec![Face {
            surface: Surface::Spline { u_knots: knots(u), v_knots: knots(v), points },
            nurbs: None,
            domain: [[0., 1.]; 2],
            loops: vec![Loop::Edges { edges: (0..4).map(|i| OrientedEdge {
                edge: i as u32, forward: true,
                pcurve: Curve2::Spline { knots: knots(1), points: vec![uv[i], uv[(i + 1) % 4]] },
            }).collect() }],
        }],
    }
}
