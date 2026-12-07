use solidcore::{Kernel, math::Point3, primitive::api_primitives::create_partial_torus};
use solidcore_convert::brep::to_record;
use solidcore_ops::{make_torus, hlr::{CurveAccuracy, Options, Placement, View, prepare, silhouettes}};
use solidcore_record::{Vec3, brep::Brep};

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let axial = View { x, y, d: z };
    let reverse = View { x, y: -y, d: -z };
    let side = View { x, y: z, d: -y };
    let tilted = View::new(Vec3::new(1., 2., 3.), y).unwrap();
    let near = View::new(Vec3::new(0.0001, 0., 1.), y).unwrap();
    let (torus, _) = make_torus([0.; 3], 20., 5.).unwrap().to_record().unwrap();
    let (shifted, _) = make_torus([4., -3., 2.], 20., 5.).unwrap().to_record().unwrap();
    for (name, body, view) in [
        ("axis", &torus, axial),
        ("axis-reversed", &shifted, reverse),
        ("side", &torus, side),
        ("oblique", &torus, tilted),
        ("near-axis", &torus, near),
    ] {
        capture(name, body, &view);
    }
    let mut kernel = Kernel::default();
    let mut sector = create_partial_torus(&mut kernel, Point3::ZERO, 20., 5., 10., 100.).unwrap();
    let (record, _) = to_record(&mut kernel, &mut sector).unwrap();
    capture("sector-axis", &record, &axial);
    capture("sector-oblique", &record, &tilted);
}

fn capture(name: &str, body: &Brep, view: &View) {
    let opts = Options::default();
    let prepared = prepare(body, &opts).unwrap();
    let place = Placement {
        body: 0,
        translation: Vec3::new(0., 0., 0.),
        rotation: [Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)],
    };
    let found = silhouettes(&prepared, &place, view, &opts).unwrap();
    let mut values = vec![
        view.x.x, view.x.y, view.x.z, view.y.x, view.y.y, view.y.z,
        found.len() as f64,
    ];
    for track in found {
        let (kind, deviation) = match track.accuracy {
            CurveAccuracy::Analytic => (0., 0.),
            CurveAccuracy::Sampled { max_sample_deviation_mm } => (1., max_sample_deviation_mm),
            CurveAccuracy::Bounded { .. } => panic!("unexpected bounded silhouette"),
        };
        values.extend([kind, deviation]);
        let last = track.points.len() - 1;
        for i in 0..=16 {
            values.extend(track.points[i * last / 16]);
        }
    }
    super::row(&format!("torus-silhouette-{name}"), values);
}
