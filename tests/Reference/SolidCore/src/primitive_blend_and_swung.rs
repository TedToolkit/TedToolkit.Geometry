// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the pinned face-edge blend and swung surface constructors.

use std::error::Error;

use solidcore::{
    Brep, Kernel, Vec3,
    curve::{curve::Curve, line::Line},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::CPoint},
    primitive::api_primitives::{create_blend_primitive, create_box, create_swung_primitive},
    topology::brep::{p1::{edges, faces, regions, vertices}, p2::is_manifold_solid},
};
use solidcore_ops::Body;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (key, second, face, aligned) in [
        ("blend", 2, 2, true), ("blend-opposite", 2, 2, false), ("blend-zero", 3, 2, true),
        ("blend-corner", 1, 1, true), ("blend-unrelated", 0, 0, true),
    ] {
        let mut b = create_box(&mut k, Vec3::ZERO, 1., 1., 1.)?;
        let e = edges(&b, None)?;
        let f = faces(&b, None)?;
        let (a, c) = if key == "blend-unrelated" { ((e[0], f[0]), (e[1], f[1])) } else { ((e[0], f[1]), (e[second], f[face])) };
        let mut row = Vec::new();
        for (edge, face) in [a, c] {
            let edge = b.edge(edge)?;
            let curve = edge.curve.as_ref().ok_or("missing box rail")?;
            for t in [0., 1.] {
                row.extend(xyz(curve.evaluate_point(&k, edge.interval.evaluate(t))?));
            }
            let face = b.face(face)?;
            if let Some(surface) = face.surface.as_ref() {
                row.extend(xyz(surface.evaluate_point(&k, face.uv_domain.evaluate(0.5, 0.5))?));
            }
        }
        let outcome = create_blend_primitive(&mut k, &mut b, a.0, a.1, c.0, c.1, aligned);
        row.extend([f64::from(outcome.is_ok()), faces(&b, None)?.len() as f64]);
        if let Ok(Some(id)) = outcome {
            let face = b.face(id)?;
            let surface = face.surface.as_ref().ok_or("missing blend surface")?;
            for v in [0., 0.27, 0.75, 1.] {
                for u in [0., 0.2, 0.5, 0.8, 1.] {
                    row.extend(xyz(surface.evaluate_point(&k, face.uv_domain.evaluate(u, v))?));
                }
            }
        }
        print_row(key, row);
    }

    k.fixes.keep_exact_pcurves = true;
    let path = circle(false)?;
    let section = line(Vec3::new(2., 0., 0.), Vec3::new(3., 0., 4.));
    let shape = create_swung_primitive(&mut k, &[path.clone()], &[section.clone()], 1.)?;
    swung("swung-periodic", &k, shape)?;
    let shape = create_swung_primitive(&mut k, &[path], &[circle(true)?], 1.)?;
    swung("swung-double-periodic", &k, shape)?;

    let turning = spline(1, &[(2., -1., 0., 1.), (3., 0., 0., 1.), (4., 2., 0., 1.)], vec![0., 0., 0.5, 1., 1.])?;
    let shape = create_swung_primitive(&mut k, &[turning], &[section.clone()], 1.)?;
    swung("swung-turn", &k, shape)?;
    let twice = spline(2, &[(2., 1., 0., 1.), (4., -3., 0., 1.), (6., 1., 0., 1.)], vec![0., 0., 0., 1., 1., 1.])?;
    let shape = create_swung_primitive(&mut k, &[twice], &[section], 1.)?;
    swung("swung-two-contacts", &k, shape)?;
    Ok(())
}

fn xyz(p: Vec3) -> [f64; 3] { [p.x, p.y, p.z] }

fn line(a: Vec3, b: Vec3) -> Curve { Curve::from(Line::from_points(a, b, 3)) }

fn circle(section: bool) -> solidcore::Result<Curve> {
    let w = 0.5_f64.sqrt();
    let basis = [(1., 0., 1.), (1., 1., w), (0., 1., 1.), (-1., 1., w), (-1., 0., 1.),
        (-1., -1., w), (0., -1., 1.), (1., -1., w), (1., 0., 1.)];
    let controls: Vec<_> = basis.into_iter().map(|(x, y, w)| if section { (3. + x, 0., y, w) } else { (x, y, 0., w) }).collect();
    spline(2, &controls, vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.])
}

fn spline(degree: usize, controls: &[(f64, f64, f64, f64)], knots: Vec<f64>) -> solidcore::Result<Curve> {
    let points = controls.iter().map(|&(x, y, z, w)| CPoint::new(x * w, y * w, z * w, w)).collect();
    Ok(Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(points, degree, knots)?, 3, true)))
}

fn swung(name: &str, k: &Kernel, brep: Brep) -> Result<(), Box<dyn Error>> {
    let face_ids = faces(&brep, None)?;
    let solid = is_manifold_solid(&brep)?;
    let mut row = vec![vertices(&brep, None)?.len() as f64, edges(&brep, None)?.len() as f64, face_ids.len() as f64,
        regions(&brep, None)?.len() as f64, f64::from(solid)];
    let mut patches = Vec::new();
    for id in face_ids {
        let face = brep.face(id)?;
        let surface = face.surface.as_ref().ok_or("missing swung surface")?;
        let chart = face.uv_domain;
        let mut values = vec![chart.min().x, chart.min().y, chart.max().x, chart.max().y];
        for (u, v) in [(0.5, 0.5), (0.1, 0.25), (0.8, 0.65)] {
            values.extend(xyz(surface.evaluate_point(k, chart.evaluate(u, v))?));
        }
        patches.push(values);
    }
    patches.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let body = Body::from_kernel(brep);
    row.push(body.area(1e-7)?);
    row.extend(patches.into_iter().flatten());
    if solid {
        row.push(body.volume(1e-7)?);
    }
    print_row(name, row);
    Ok(())
}

fn print_row(key: &str, values: Vec<f64>) {
    print!("{key}");
    for x in values { print!("\t{x:.17e}"); }
    println!();
}
