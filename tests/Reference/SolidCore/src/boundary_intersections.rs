use solidcore::{Kernel, Vec3, curve::curve::Curve,
    intersect::api_intersectors::{BrepOperands, intersect_breps, intersect_curve_brep},
    primitive::{api_curves::create_line_segment, api_primitives::{create_box, create_cylinder}}};

pub(super) fn run() {
    let mut kernel = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    for (key, offset) in [("crossing", [1., 1., 1.]), ("shared-face", [2., 0., 0.]), ("shared-edge", [2., 2., 0.]),
        ("shared-vertex", [2., 2., 2.]), ("disjoint", [3., 3., 3.]), ("self", [0.; 3])] {
        let mut first = create_box(&mut kernel, Vec3::ZERO, 2., 2., 2.).unwrap();
        let mut second = create_box(&mut kernel, vec(offset), 2., 2., 2.).unwrap();
        let operands = if key == "self" { BrepOperands::Same(&mut first) } else { BrepOperands::Two(&mut first, &mut second) };
        let (hit, status) = intersect_breps(&kernel, operands, true);
        super::row(&format!("brep-boundary-{key}"), observations(&kernel, status.is_ok(), &hit.curves, &hit.points.unwrap()));
    }

    for (key, start, end) in [
        ("through", [0.5, 1., -1.], [0.5, 1., 3.]), ("edge", [0., 0., -1.], [0., 0., 3.]),
        ("overlap", [0.25, 1., 0.], [1.75, 1., 0.]), ("disjoint", [3., 1., -1.], [3., 1., 3.]),
    ] {
        let mut body = create_box(&mut kernel, Vec3::ZERO, 2., 2., 2.).unwrap();
        let curve = Curve::from(create_line_segment(vec(start), vec(end)).unwrap());
        let hit = intersect_curve_brep(&kernel, &curve, &mut body);
        let row = match hit {
            Ok(hit) => observations(&kernel, true, &hit.curves, &hit.points),
            Err(_) => vec![0., 0., 0.],
        };
        super::row(&format!("brep-curve-{key}"), row);
    }

    let mut first = create_cylinder(&mut kernel, Vec3::ZERO, 2., 4.).unwrap();
    let mut second = create_box(&mut kernel, Vec3::new(-3., -3., 1.), 6., 6., 2.).unwrap();
    let (hit, status) = intersect_breps(&kernel, BrepOperands::Two(&mut first, &mut second), true);
    status.unwrap();
    let mut rows: Vec<_> = hit.curves.iter().map(|curve| {
        let range = curve.natural_interval();
        let a = curve.evaluate_point(&kernel, range.min()).unwrap();
        let m = curve.evaluate_point(&kernel, range.evaluate(0.5)).unwrap();
        let b = curve.evaluate_point(&kernel, range.max()).unwrap();
        [a.z, a.x.hypot(a.y), m.z, m.x.hypot(m.y), b.z, b.x.hypot(b.y), a.distance(b)]
    }).collect();
    rows.sort_by(|a, b| a[0].total_cmp(&b[0]));
    super::row("brep-boundary-curved", [rows.len() as f64, hit.points.unwrap().len() as f64].into_iter().chain(rows.into_iter().flatten()));
}

fn vec([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

fn observations(k: &Kernel, ok: bool, curves: &[Curve], points: &[Vec3]) -> Vec<f64> {
    let mut row = vec![f64::from(ok), curves.len() as f64, points.len() as f64];
    for curve in curves {
        let t = curve.natural_interval();
        for f in [0., 1.] {
            let p = curve.evaluate_point(k, t.evaluate(f)).unwrap();
            row.extend([p.x, p.y, p.z]);
        }
    }
    for p in points {
        row.extend([p.x, p.y, p.z]);
    }
    row
}
