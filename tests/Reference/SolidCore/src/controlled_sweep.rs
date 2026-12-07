use solidcore::{Kernel, Vec3};
use solidcore::curve::curve::Curve as KCurve;
use solidcore::nurbs::b_spline_curve::BSplineCurve;
use solidcore::sweep::stations::{Laws, Orientation, Path, Piece, RailFit, Stop, fractions, stations};
use solidcore_ops::sweep::{Curve, controlled::{ControlledSweep, Piece as OpsPiece, sweep_controlled}};
use solidcore_record::brep::Loop;
use std::{error::Error, f64::consts::{FRAC_PI_2, TAU}};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let z = 1. + 1.25 * FRAC_PI_2;
    let helix = Path { pieces: vec![
        Piece::Helix { centre: Vec3::ZERO, axis: Vec3::Z, start: Vec3::new(3., 0., 1.), angle: FRAC_PI_2, rise: 1.25 },
        Piece::Line { a: Vec3::new(0., 3., z), b: Vec3::new(-6., 3., z + 2.5) },
    ] };
    let law = Laws { twist: -0.8, end_scale: 0.65, ..Laws::default() };
    let join = helix.joints()?[0];
    sample("control-helix", &k, &helix, Vec3::Z, &law, &[Stop::At(1.), Stop::At(0.), Stop::At(0.2), Stop::At(join), Stop::At(0.7)])?;
    emit("control-helix-grid", &fractions(&helix, &law)?);
    let arc = Path { pieces: vec![Piece::Arc { centre: Vec3::new(-8., 0., 0.), axis: -Vec3::Y, start: Vec3::ZERO, angle: 1.1 }] };
    for (key, orientation) in [("control-parallel", Orientation::Parallel),
        ("control-upright", Orientation::Direction(Vec3::new(1., 1., 0.)))] {
        let laws = Laws { orientation, twist: 0.3, end_scale: 1.8, min_crossing: 0.2, min_across: 0.1, ..Laws::default() };
        sample(key, &k, &arc, Vec3::Z, &laws, &[Stop::At(0.), Stop::At(0.37), Stop::At(0.9), Stop::At(1.)])?;
    }
    let corner = Path { pieces: vec![Piece::Line { a: Vec3::ZERO, b: Vec3::Z * 4. },
        Piece::Line { a: Vec3::Z * 4., b: Vec3::new(3., 0., 4.) }] };
    let corner_at = corner.corner_fractions()?[0];
    emit("control-corner-grid", &fractions(&corner, &Laws::default())?);
    sample("control-corner", &k, &corner, Vec3::Z, &Laws::default(),
        &[Stop::At(corner_at - 1e-7), Stop::Corner(0), Stop::At(corner_at), Stop::At(1.)])?;

    let path = Path { pieces: vec![Piece::Line { a: Vec3::ZERO, b: Vec3::Z * 10. }] };
    let a = KCurve::from(BSplineCurve::create_line_segment(3, Vec3::new(2., 0., 0.), Vec3::new(4., 1., 10. + 2e-10))?);
    let b = KCurve::from(BSplineCurve::create_line_segment(3, Vec3::new(6., 0., 0.), Vec3::new(10., 3., 10.))?);
    sample("control-one-guide", &k, &path, Vec3::Z, &Laws { rails: vec![&a], ..Laws::default() },
        &[Stop::At(0.), Stop::At(0.3), Stop::At(1.)])?;
    sample("control-two-guides", &k, &path, Vec3::Z, &Laws { rails: vec![&a, &b], rail_fit: RailFit::Stretch, ..Laws::default() },
        &[Stop::At(0.), Stop::At(0.3), Stop::At(1.)])?;
    emit("control-rail-corner", &[flag(stations(&k, &corner, Vec3::Z, &Laws { rails: vec![&a], ..Laws::default() },
        &[Stop::Corner(0)]).is_err())]);

    ops_cases()?;
    Ok(())
}

fn sample(key: &str, k: &Kernel, path: &Path, normal: Vec3, laws: &Laws, stops: &[Stop]) -> Result<(), Box<dyn Error>> {
    let values = stations(k, path, normal, laws, stops)?;
    let mut result = Vec::new();
    for s in values {
        for v in [s.at, s.m[0], s.m[1], s.m[2]] {
            result.extend([v.x, v.y, v.z]);
        }
    }
    emit(key, &result);
    Ok(())
}

fn ops_cases() -> Result<(), Box<dyn Error>> {
    let q = [[-1., -1., 0.], [1., -1., 0.], [1., 1., 0.], [-1., 1., 0.]];
    let mut profile: Vec<Curve> = (0..4).map(|i| line(q[i], q[(i + 1) % 4])).collect();
    profile.swap(0, 2);
    profile[1] = line(q[2], q[1]);
    let normal = [0., 0., 1.];
    let path = [OpsPiece::Line { a: [0.; 3], b: [0., 0., 10.] }];
    let guide = line([4., 0., 0.], [5., 0., 10.]);
    for (key, laws) in [
        ("control-frustum", ControlledSweep { end_scale: 2., ..ControlledSweep::default() }),
        ("control-railed-body", ControlledSweep { rails: vec![guide], ..ControlledSweep::default() }),
    ] {
        let (body, traced) = sweep_controlled(&profile, normal, &path, &laws)?;
        let (record, _) = body.to_record()?;
        let mut values = vec![body.volume(1e-9)?, body.area(1e-8)?, record.faces.len() as f64,
            traced.start.len() as f64, traced.end.len() as f64, traced.walls.len() as f64];
        let mut walls = traced.walls;
        walls.sort_by_key(|entry| entry.1);
        for (face, input) in walls {
            let Curve::Line { start, end } = profile[input] else { return Err("wrong controlled wall input".into()); };
            let points: Vec<_> = record.faces[face].loops.iter().filter_map(|lp| match lp { Loop::Edges { edges } => Some(edges), _ => None })
                .flat_map(|edges| edges.iter().flat_map(|edge| record.edges[edge.edge as usize].vertices))
                .map(|v| record.vertices[v as usize].point).collect();
            let owns = |p: [f64; 3]| points.iter().any(|q| (0..3).all(|i| (p[i] - q[i]).abs() <= 1e-9));
            values.push(flag(owns(start) && owns(end)));
        }
        emit(key, &values);
    }
    let (twisted, traced) = sweep_controlled(&profile, normal, &path, &ControlledSweep {
        twist: FRAC_PI_2, end_scale: 2., ..ControlledSweep::default()
    })?;
    let (record, _) = twisted.to_record()?;
    let mut end: Vec<_> = record.faces[traced.end[0]].loops.iter().filter_map(|lp| match lp { Loop::Edges { edges } => Some(edges), _ => None })
        .flat_map(|edges| edges.iter().flat_map(|edge| record.edges[edge.edge as usize].vertices))
        .map(|v| record.vertices[v as usize].point).collect();
    end.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    end.dedup();
    emit("control-twisted-end", &end.into_iter().flatten().collect::<Vec<_>>());

    let bent = [
        Curve::Nurbs { degree: 1, points: vec![[-1., -1., 0., 1.], [1., -1., 0., 1.], [1., 1., 0., 1.]],
            knots: vec![0., 0., 0.5, 1., 1.] },
        line(q[2], q[3]), line(q[3], q[0]),
    ];
    let (body, traced) = sweep_controlled(&bent, normal, &path, &ControlledSweep::default())?;
    let mut sources: Vec<_> = traced.walls.into_iter().map(|(_, i)| i).collect();
    sources.sort_unstable();
    let mut kinked = vec![body.volume(1e-9)?];
    kinked.extend(sources.into_iter().map(|x| x as f64));
    emit("control-profile-kink", &kinked);

    let closed = [OpsPiece::Arc { centre: [-20., 0., 0.], axis: [0., 1., 0.], start: [0.; 3], angle: TAU }];
    let corner = [path[0], OpsPiece::Line { a: [0., 0., 10.], b: [10., 0., 10.] }];
    emit("control-body-refusals", &[
        flag(sweep_controlled(&profile, normal, &closed, &ControlledSweep::default()).is_err()),
        flag(sweep_controlled(&profile, normal, &corner, &ControlledSweep::default()).is_err()),
        flag(sweep_controlled(&profile, normal, &path, &ControlledSweep { twist: 5. * TAU, ..ControlledSweep::default() }).is_err()),
        flag(sweep_controlled(&profile, normal, &path, &ControlledSweep { end_scale: 101., ..ControlledSweep::default() }).is_err()),
    ]);

    let arc = [OpsPiece::Arc { centre: [-20., 0., 0.], axis: [0., -1., 0.], start: [0.; 3], angle: 0.8 }];
    let (curved, _) = sweep_controlled(&profile, normal, &arc, &ControlledSweep::default())?;
    super::skin_ends::emit_body("control-arc-body", &curved)?;

    let start = Vec3::new(8., 0., 0.);
    let normal = Vec3::new(0., 8., 2.).unitize()?;
    let y = normal.cross(Vec3::X);
    let q = [start - Vec3::X - y, start + Vec3::X - y, start + Vec3::X + y, start - Vec3::X + y];
    let arr = |p: Vec3| [p.x, p.y, p.z];
    let profile: Vec<_> = (0..4).map(|i| line(arr(q[i]), arr(q[(i+1)%4]))).collect();
    let helix = [OpsPiece::Helix { centre: [0.; 3], axis: [0., 0., 1.], start: arr(start), angle: 0.6, rise: 2. }];
    let (curved, _) = sweep_controlled(&profile, arr(normal), &helix, &ControlledSweep::default())?;
    super::skin_ends::emit_body("control-helix-body", &curved)?;
    Ok(())
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }
fn flag(value: bool) -> f64 { f64::from(u8::from(value)) }
fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
