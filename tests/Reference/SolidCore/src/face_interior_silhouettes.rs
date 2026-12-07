use solidcore::{Kernel, math::Point3, primitive::api_primitives::{
    create_partial_cylinder, create_partial_sphere, create_sphere_no_pole,
}};
use solidcore_convert::brep::to_record;
use solidcore_ops::{make_box, make_cone, make_cylinder, make_sphere, hlr::{
    CurveAccuracy, Options, Placement, View, prepare, silhouettes,
}};
use solidcore_record::{Vec2, Vec3, brep::Brep, profile::Seg2};

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let axial = View { x, y, d: z };
    let side = View { x, y: z, d: -y };
    let diagonal = (x + y) / 2_f64.sqrt();
    let sector_view = View { x: diagonal, y: z, d: (x - y) / 2_f64.sqrt() };
    let tilted = View { x, y: (y - z) / 2_f64.sqrt(), d: (y + z) / 2_f64.sqrt() };
    let (cube, _) = make_box([0.; 3], [3., 4., 5.]).unwrap().to_record().unwrap();
    let (cylinder, _) = make_cylinder([0.; 3], 3., 7.).unwrap().to_record().unwrap();
    let (cone, _) = make_cone([0.; 3], 5., 0., 7.).unwrap().to_record().unwrap();
    let (frustum, _) = make_cone([0.; 3], 2., 5., 7.).unwrap().to_record().unwrap();
    let (sphere, _) = make_sphere([2., -3., 4.], 6.).unwrap().to_record().unwrap();
    for (name, body, view) in [
        ("box", &cube, tilted),
        ("cylinder-side", &cylinder, side),
        ("cylinder-end", &cylinder, axial),
        ("cylinder-oblique", &cylinder, tilted),
        ("cone-side", &cone, side),
        ("cone-end", &cone, axial),
        ("frustum-oblique", &frustum, tilted),
        ("sphere-translated", &sphere, tilted),
    ] {
        capture(name, body, &view);
    }
    let mut kernel = Kernel::default();
    let partial_cylinder = create_partial_cylinder(&mut kernel, Point3::ZERO, 3., 7., 10., 100.).unwrap();
    let partial_sphere = create_partial_sphere(&mut kernel, Point3::ZERO, 6., 10., 65.).unwrap();
    let multipatch = create_sphere_no_pole(&mut kernel, Point3::ZERO, 6.).unwrap();
    for (name, mut body, view) in [
        ("cylinder-sector", partial_cylinder, sector_view),
        ("sphere-sector", partial_sphere, axial),
        ("sphere-patches", multipatch, tilted),
    ] {
        let (record, _) = to_record(&mut kernel, &mut body).unwrap();
        capture(name, &record, &view);
    }
}

fn capture(name: &str, body: &Brep, view: &View) {
    let opts = Options::default();
    let prepared = prepare(body, &opts).unwrap();
    let placement = Placement {
        body: 0,
        translation: Vec3::new(0., 0., 0.),
        rotation: [Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)],
    };
    let found = silhouettes(&prepared, &placement, view, &opts).unwrap();
    let mut rows: Vec<[f64; 8]> = found.into_iter().map(|silhouette| {
        assert_eq!(silhouette.accuracy, CurveAccuracy::Analytic, "{name}");
        match silhouette.geometry.as_slice() {
            [Seg2::Line { a, b }] => {
                let (mut a, mut b) = ([a.x, a.y], [b.x, b.y]);
                if b < a { std::mem::swap(&mut a, &mut b); }
                [1., a[0], a[1], b[0], b[1], 0., 0., 0.]
            }
            [Seg2::Arc { center, radius, start, sweep }] => {
                circular(*center, *radius, *start, *sweep)
            }
            pieces @ [Seg2::Conic { a, apex, b, w }, ..] => {
                let center = ((*a + *b) / 2. - *apex * (w * w)) / (1. - w * w);
                let radial = *a - center;
                let radius = radial.x.hypot(radial.y);
                let sweep = pieces.iter().map(|piece| match piece {
                    Seg2::Conic { a, b, .. } => {
                        let (a, b) = (*a - center, *b - center);
                        assert!((a.x.hypot(a.y) - radius).abs() < 1e-8, "{name}");
                        assert!((b.x.hypot(b.y) - radius).abs() < 1e-8, "{name}");
                        (a.x * b.y - a.y * b.x).atan2(a.x * b.x + a.y * b.y)
                    }
                    other => panic!("{name}: unexpected conic piece: {other:?}"),
                }).sum::<f64>();
                circular(center, radius, radial.y.atan2(radial.x), sweep)
            }
            other => panic!("{name}: unexpected exact silhouette: {other:?}"),
        }
    }).collect();
    rows.sort_by(|a, b| a.iter().zip(b).map(|(x,y)| x.total_cmp(y)).find(|cmp| !cmp.is_eq()).unwrap_or(std::cmp::Ordering::Equal));
    super::row(&format!("face-silhouette-{name}"), [rows.len() as f64].into_iter().chain(rows.into_iter().flatten()));
}

fn circular(center: Vec2, radius: f64, start: f64, sweep: f64) -> [f64; 8] {
    let mid = start + sweep / 2.;
    let (mx, my) = if sweep.abs() >= std::f64::consts::TAU - 1e-10 {
        (0., 0.)
    } else {
        (mid.cos(), mid.sin())
    };
    [2., center.x, center.y, radius, sweep.abs(), mx, my, 0.]
}
