// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observations from the public swung and offset profile constructors.

use std::error::Error;

use solidcore::{
    Brep, Kernel, Vec3,
    curve::{curve::Curve, line::Line},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::CPoint},
    primitive::api_primitives::{create_offset_profile, create_swung_primitive},
    topology::brep::p1::faces,
};
use solidcore_ops::Body;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.keep_exact_pcurves = true;
    let profile = line([2., 0., 0.], [3., 0., 4.]);
    let path = line([4., -2., 0.], [6., 2., 0.]);
    let body = create_swung_primitive(&mut k, &[path.clone()], &[profile.clone()], 1.5)?;
    emit_swung("swung-line", &k, body)?;
    let outside = line([2., 2., 0.], [2., 2., 3.]);
    let no_contact = line([4., -2., 0.], [5., -1., 0.]);
    let body = create_swung_primitive(&mut k, &[no_contact], &[outside], 1.)?;
    emit_swung("swung-fallback", &k, body)?;

    let rational = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(vec![
        CPoint::new(3., -2., 0., 1.),
        CPoint::new(7.5, 0., 0., 1.5),
        CPoint::new(3., 2., 0., 1.),
    ], 2, vec![2., 2., 2., 5., 5., 5.])?, 3, true));
    let other_path = line([3., 2., 0.], [2., 4., 0.]);
    let other_profile = line([3., 0., 4.], [2., 0., 7.]);
    let body = create_swung_primitive(&mut k, &[rational, other_path], &[profile, other_profile], 2.)?;
    emit_swung("swung-pairs", &k, body)?;

    let square = polygon(&[[0., 0., 0.], [8., 0., 0.], [8., 6., 0.], [0., 6., 0.]]);
    for (name, distance, side, round, shell) in [
        ("offset-inset", 1., 1, false, false),
        ("offset-outer", 1., 2, false, false),
        ("offset-both", 1., 3, false, false),
        ("offset-inset-shell", 1., 1, false, true),
        ("offset-round-shell", 1., 2, true, true),
        ("offset-negative", -1., 1, false, false),
    ] {
        emit_offset(name, &mut k, &square, distance, side, round, shell)?;
    }
    let mut holed = square;
    holed.extend(polygon(&[[3., 2., 0.], [3., 4., 0.], [5., 4., 0.], [5., 2., 0.]]));
    emit_offset("offset-hole", &mut k, &holed, 0.5, 1, false, false)?;
    Ok(())
}

fn line(a: [f64; 3], b: [f64; 3]) -> Curve {
    let point = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z);
    Curve::from(Line::from_points(point(a), point(b), 3))
}

fn polygon(points: &[[f64; 3]]) -> Vec<Curve> {
    (0..points.len()).map(|i| line(points[i], points[(i + 1) % points.len()])).collect()
}

fn emit_swung(name: &str, k: &Kernel, brep: Brep) -> Result<(), Box<dyn Error>> {
    let mut patches = Vec::new();
    for id in faces(&brep, None)? {
        let face = brep.face(id)?;
        let surface = face.surface.as_ref().ok_or("missing swung surface")?;
        let chart = face.uv_domain;
        let center = surface.evaluate_point(k, chart.evaluate(0.5, 0.5))?;
        let mut row = vec![chart.min().x, chart.min().y, chart.max().x, chart.max().y, center.x, center.y, center.z];
        for (u, v) in [(0.1, 0.25), (0.8, 0.65)] {
            let point = surface.evaluate_point(k, chart.evaluate(u, v))?;
            row.extend([point.x, point.y, point.z]);
        }
        patches.push(row);
    }
    patches.sort_by(|a, b| a[6].total_cmp(&b[6]).then(a[1].total_cmp(&b[1])));
    let body = Body::from_kernel(brep);
    let (record, _) = body.to_record()?;
    let row = [record.vertices.len() as f64, record.edges.len() as f64, record.faces.len() as f64,
        record.shells.len() as f64, body.area(1e-8)?];
    print_row(name, row.into_iter().chain(patches.into_iter().flatten()));
    Ok(())
}

fn emit_offset(name: &str, k: &mut Kernel, curves: &[Curve], distance: f64, side: u64, round: bool, shell: bool) -> Result<(), Box<dyn Error>> {
    let input: Vec<_> = curves.iter().map(Some).collect();
    let body = Body::from_kernel(create_offset_profile(k, &input, distance, side, round, shell)?);
    let (record, _) = body.to_record()?;
    let loops = record.faces.iter().map(|face| face.loops.len()).sum::<usize>();
    print_row(name, [record.faces.len() as f64, loops as f64, body.area(1e-8)?]);
    Ok(())
}

fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for x in row {
        print!("\t{x:.17e}");
    }
    println!();
}
