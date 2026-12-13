use solidcore_ops::{Body, sweep::{Affine, Curve, Ends, loft, loft_sheet, sweep_stations}};
use std::{error::Error, f64::consts::TAU};
use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let uneven = [strips([0.; 3], 0.), strips([1., 6., 3.], 5.), strips([0., 2., 0.], 10.)];
    let merged = [strips([0.; 3], 0.), strips([0.; 3], 5.)];
    let band = [square(0., 0., 10., 0.), square(1., 1., 8., 5.), square(0., 0., 10., 10.)];
    let diamond = [square(0., 0., 10., 0.), polygon(&[[5., 0., 5.], [10., 5., 5.], [5., 10., 5.], [0., 5., 5.]])];
    let kink = [vec![kinked(0.)], vec![kinked(5.)]];
    let snapped = [vec![near_kink(0., 0.5)], vec![near_kink(5., 0.5005)]];
    let rephased = [square(0., 0., 10., 0.), polygon(&[[10., 10., 6.], [10., 0., 6.], [0., 0., 6.], [0., 10., 6.]])];
    for (key, cases, degree) in [
        ("uneven", &uneven[..], 2), ("merged", &merged[..], 1), ("band", &band[..], 2),
        ("diamond", &diamond[..], 1), ("kink", &kink[..], 1), ("rephased", &rephased[..], 1),
        ("near-knot", &snapped[..], 1),
    ] {
        let (body, sources) = loft_sheet(cases, degree).map_err(|failure| format!("sheet {key}: {failure:?}"))?;
        emit_body(&format!("profile-sheet-{key}"), &body, sources)?;
    }

    let simple = [square(0., 0., 10., 0.), square(2.5, 2.5, 5., 10.)];
    let circles = [vec![circle(5., 0.)], vec![circle(3., 10.)]];
    let hollow = [holed(0.), holed(5.)];
    let warped = [square(0., 0., 10., 0.), polygon(&[[0., 0., 5.], [10., 0., 6.], [10., 10., 5.], [0., 10., 6.]]), square(0., 0., 10., 10.)];
    for (key, cases, degree, cap) in [
        ("square", &simple[..], 1, true), ("circles", &circles[..], 1, true),
        ("hollow", &hollow[..], 1, true), ("warped", &warped[..], 2, true),
        ("open", &uneven[..], 2, false), ("unequal", &[square(0., 0., 10., 0.), polygon(&[[0., 0., 6.], [5., 0., 6.], [10., 0., 6.], [10., 10., 6.], [0., 10., 6.]])][..], 1, true),
    ] {
        let body = loft(cases, degree, cap).map_err(|failure| format!("loft {key}: {failure:?}"))?;
        emit_body(&format!("profile-loft-{key}"), &body, None)?;
    }
    let fixed_open = [vec![line([0.; 3], [4., 0., 0.])], vec![line([0.; 3], [4., 0., 3.])]];
    let (fixed_sheet, fixed_sources) = loft_sheet(&fixed_open, 1).map_err(|failure| format!("fixed sheet: {failure:?}"))?;
    emit_body("profile-sheet-fixed-vertex", &fixed_sheet, fixed_sources)?;
    let fixed_vertex = [polygon(&[[0.; 3], [4., 0., 0.], [0., 3., 0.]]),
        polygon(&[[0.; 3], [4., 0., 3.], [0., 3., 2.]])];
    let fixed_edge = [polygon(&[[0.; 3], [4., 0., 0.], [4., 3., 0.], [0., 3., 0.]]),
        polygon(&[[0.; 3], [4., 0., 0.], [4., 1.8, 2.4], [0., 1.8, 2.4]])];
    let collapsed_rim = [vec![circle_spline(3., 0.)], vec![circle_spline(0., 6.)]];
    for (key, cases, capped) in [
        ("fixed-vertex", &fixed_vertex[..], true), ("fixed-edge", &fixed_edge[..], true),
        ("collapsed-rim", &collapsed_rim[..], false),
    ] {
        let name = format!("profile-loft-{key}");
        match loft(cases, 1, capped) {
            Ok(body) => emit_body(&name, &body, None).map_err(|failure| format!("{key} export: {failure}"))?,
            Err(failure) => {
                eprintln!("{key}: {failure:?}");
                print_row(&name, [-1.]);
            }
        }
    }
    let mut gap = uneven.clone();
    gap[1][1] = line([8., 8., 5.], [10., 3., 5.]);
    let coplanar = [square(0., 0., 10., 0.), square(2., 2., 6., 0.)];
    if let Ok(body) = loft(&coplanar, 1, true) {
        emit_body("profile-loft-coplanar", &body, None)?;
    }
    let one = [merged[0].clone()];
    let unequal = [merged[0].clone(), merged[1][..1].to_vec()];
    print_row("profile-loft-refusals", [
        loft_sheet(&one, 1).is_err(), loft_sheet(&unequal, 1).is_err(), loft_sheet(&merged, 0).is_err(),
        loft_sheet(&merged, 4).is_err(), loft_sheet(&[vec![], vec![]], 1).is_err(), loft_sheet(&gap, 2).is_err(),
        loft(&uneven, 2, true).is_err(), loft(&coplanar, 1, true).is_err(),
    ].map(|refused| u8::from(refused) as f64));

    let profile = square(-1., -1., 2., 0.);
    let prism = [station(1., 0., 0.), station(1., 0., 5.), station(1., 0., 10.)];
    let scaled = [station(1., 0., 0.), station(1.5, 0., 5.), station(2., 0., 10.)];
    let shear = [station(1., 0., 0.), station(1., 0.4, 4.), station(1., 1., 10.)];
    for (key, maps, ends) in [
        ("prism", &prism[..], Ends::Capped), ("scaled", &scaled[..], Ends::Capped),
        ("shear", &shear[..], Ends::Capped), ("open", &prism[..], Ends::Open),
    ] {
        emit_body(&format!("profile-station-{key}"), &sweep_stations(&profile, maps, ends)?, None)?;
    }
    let radial = polygon(&[[4., 0., -1.], [6., 0., -1.], [6., 0., 1.], [4., 0., 1.]]);
    let turn = (0..=8).map(|i| {
        let (s, c) = if i == 8 { (0., 1.) } else { (TAU * i as f64 / 8.).sin_cos() };
        Affine { m: [[c, s, 0.], [-s, c, 0.], [0., 0., 1.]], t: [0.; 3] }
    }).collect::<Vec<_>>();
    let joined = sweep_stations(&radial, &turn, Ends::Joined).map_err(|failure| format!("joined stations: {failure:?}"))?;
    emit_body("profile-station-joined", &joined, None)?;
    let mut radial_hole = polygon(&[[4., 0., -2.], [8., 0., -2.], [8., 0., 2.], [4., 0., 2.]]);
    radial_hole.extend(polygon(&[[5., 0., -1.], [5., 0., 1.], [7., 0., 1.], [7., 0., -1.]]));
    let hollow_joined = sweep_stations(&radial_hole, &turn, Ends::Joined)
        .map_err(|failure| format!("joined hollow stations: {failure:?}"))?;
    emit_body("profile-station-joined-hollow", &hollow_joined, None)?;
    let (record, _) = hollow_joined.to_record()?;
    let mut regions = vec![record.regions.len() as f64, record.regions.iter().filter(|r| r.void).count() as f64,
        record.shells.len() as f64];
    for point in [[4.5, 0., 0.], [6., 0., 0.], [0.; 3]] {
        let class = hollow_joined.classify_point(point)?;
        regions.push(u8::from(matches!(class, solidcore_ops::measure::PointClass::Inside)) as f64);
    }
    print_row("profile-station-joined-hollow-regions", regions);
    let singular = [prism[0], station(0., 0., 5.)];
    let far = [prism[0], station(1., 0., 1e9 + 1.)];
    let large = [prism[0], station(1e6, 0., 5.)];
    print_row("profile-station-refusals", [
        sweep_stations(&profile, &prism[..1], Ends::Open).is_err(),
        sweep_stations(&profile, &singular, Ends::Open).is_err(),
        sweep_stations(&profile, &far, Ends::Open).is_err(),
        sweep_stations(&profile, &large, Ends::Open).is_err(),
        sweep_stations(&profile, &prism, Ends::Joined).is_err(),
    ].map(|refused| u8::from(refused) as f64));
    Ok(())
}

fn station(scale: f64, shear: f64, z: f64) -> Affine {
    Affine { m: [[scale, 0., 0.], [shear, scale, 0.], [0., 0., 1.]], t: [0., 0., z] }
}

fn strips(y: [f64; 3], z: f64) -> Vec<Curve> {
    vec![line([0., y[0], z], [5., y[1], z]), line([5., y[1], z], [10., y[2], z])]
}

fn kinked(z: f64) -> Curve {
    Curve::Nurbs { degree: 1, points: vec![[0., 0., z, 1.], [3., 2., z, 1.], [10., 0., z, 1.]],
        knots: vec![3., 3., 4., 8., 8.] }
}

fn near_kink(z: f64, knot: f64) -> Curve {
    Curve::Nurbs { degree: 1, points: vec![[0., 0., z, 1.], [3., 2., z, 1.], [10., 0., z, 1.]],
        knots: vec![0., 0., knot, 1., 1.] }
}

fn circle(radius: f64, z: f64) -> Curve {
    Curve::Arc { center: [0., 0., z], axis: [0., 0., 1.], reference: [1., 0., 0.], radius, start: 0., end: TAU }
}

fn circle_spline(radius: f64, z: f64) -> Curve {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let controls = [[1., 0., 1.], [1., 1., w], [0., 1., 1.], [-1., 1., w], [-1., 0., 1.],
        [-1., -1., w], [0., -1., 1.], [1., -1., w], [1., 0., 1.]];
    Curve::Nurbs { degree: 2, points: controls.map(|[x, y, q]| [radius * x, radius * y, z, q]).to_vec(),
        knots: vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.] }
}

fn holed(z: f64) -> Vec<Curve> {
    let mut all = square(0., 0., 10., z);
    all.extend(polygon(&[[2., 2., z], [2., 8., z], [8., 8., z], [8., 2., z]]));
    all
}

fn square(x: f64, y: f64, size: f64, z: f64) -> Vec<Curve> {
    polygon(&[[x, y, z], [x + size, y, z], [x + size, y + size, z], [x, y + size, z]])
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn polygon(corners: &[[f64; 3]]) -> Vec<Curve> {
    corners.iter().copied().enumerate().map(|(i, start)| line(start, corners[(i + 1) % corners.len()])).collect()
}

pub(super) fn emit_body(key: &str, body: &Body, sources: Option<Vec<Vec<usize>>>) -> Result<(), Box<dyn Error>> {
    let (record, _) = body.to_record()?;
    let lamina = record.edges.iter().filter(|edge| edge.uses.len() == 1).count();
    let mut values = vec![record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
        lamina as f64, body.area(1e-8)?, body.volume(1e-8).unwrap_or(0.)];
    let mut sources = sources.unwrap_or_default();
    sources.sort_unstable();
    values.push(sources.len() as f64);
    for from in sources {
        values.push(from.len() as f64);
        values.extend(from.into_iter().map(|i| i as f64));
    }
    for vertex in record.vertices { values.extend(vertex.point); }
    print_row(key, values);
    Ok(())
}
