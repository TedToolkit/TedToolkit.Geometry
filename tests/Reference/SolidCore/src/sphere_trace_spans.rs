// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Inputs follow the regressions in intersect/surface_intersector/sphere_span.rs.

use solidcore::{Kernel, Point2, Vec3};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::intersect::surface_intersector::sphere_span::{
    Refusal, SpanImage, SpanSweep, SweepRefusal, fit_monotone_sweep, sphere_bezier_image, sphere_bezier_sweep,
};
use solidcore::nurbs::b_spline_surface_n_lib::p2::EvaluateFlags;
use solidcore::surface::{sphere::Sphere, surface::Surface};

fn line(a: Point2, b: Point2) -> [Vec3; 4] {
    let d = (b - a) / 3.;
    [Vec3::new(a.x, a.y, 0.), Vec3::new(a.x + d.x, a.y + d.y, 0.),
        Vec3::new(b.x - d.x, b.y - d.y, 0.), Vec3::new(b.x, b.y, 0.)]
}

fn chains(k: &Kernel, sphere: &Surface, points: &[Point2]) -> (Vec<Vec3>, Vec<Vec3>) {
    let (mut uv, mut xyz) = (Vec::new(), Vec::new());
    for (i, &p) in points.iter().enumerate() {
        let a = i.saturating_sub(1);
        let b = (i + 1).min(points.len() - 1);
        let d = (points[b] - points[a]) / (b - a) as f64;
        let jet = sphere.evaluate(k, p, 1, 1, EvaluateFlags::default()).unwrap();
        let offset = (jet[1][0] * d.x + jet[0][1] * d.y) / 3.;
        let q = jet[0][0];
        let p = Vec3::new(p.x, p.y, 0.);
        let d = Vec3::new(d.x, d.y, 0.) / 3.;
        if i > 0 {
            uv.push(p - d);
            xyz.push(q - offset);
        }
        uv.push(p);
        xyz.push(q);
        if i + 1 < points.len() {
            uv.push(p + d);
            xyz.push(q + offset);
        }
    }
    (uv, xyz)
}

fn image_code(image: SpanImage) -> (u8, f64) {
    match image {
        SpanImage::Certified(bound) => (0, bound),
        SpanImage::NotCertified(Refusal::Off) => (1, 0.),
        SpanImage::NotCertified(Refusal::Depth) => (2, 0.),
        SpanImage::NotCertified(Refusal::Enclosure) => (3, 0.),
        SpanImage::NotASphere => unreachable!(),
    }
}

fn sweep_code(sweep: SpanSweep) -> u8 {
    match sweep {
        SpanSweep::Free => 0,
        SpanSweep::Monotone => 1,
        SpanSweep::TurnsBack => 2,
        SpanSweep::NotASphere => unreachable!(),
    }
}

fn write_controls(controls: &[Vec3]) {
    for p in controls {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let k = Kernel::default();
    let sphere = Surface::from(Sphere::create_canonical(&k, &Axis2Placement::new(
        Vec3::new(1., -2., 3.), Vec3::new(0., 0.6, 0.8), Vec3::X), 6.)?);
    for (key, a, b, tolerance) in [
        ("interior", (0.05, 0.3), (0.1, 0.4), 0.01),
        ("knot-crossing", (0.23, 0.48), (0.27, 0.52), 0.01),
        ("near-pole", (0.6, 0.97), (0.62, 0.999), 0.01),
        ("falling", (0.77, 0.15), (0.73, 0.17), 0.01),
        ("seam-clamp", (0.01, 0.4), (-0.01, 0.42), 1.),
        ("pole-clamp", (0.30, 0.98), (0.31, 1.02), 1.),
        ("pole-end", (0.30, 0.98), (0.31, 1.), 0.01),
        ("off-image", (0.97, 0.9), (0.99, 0.99), 0.01),
        ("zero-tolerance", (0.2, 0.3), (0.2 + 1e-7, 0.3 + 1e-7), 0.),
        ("zigzag", (0.30, 0.995), (0.32, 0.996), 0.01),
        ("nonmonotone-polygon", (0.30, 0.995), (0.32, 0.996), 0.01),
    ] {
        let (a, b) = (Point2::new(a.0, a.1), Point2::new(b.0, b.1));
        let mut uv = line(a, b);
        let (_, xyz) = chains(&k, &sphere, &[a, b]);
        let xyz: [Vec3; 4] = xyz.try_into().unwrap();
        match key {
            "off-image" => uv[1].x = uv[0].x - 10.,
            "zigzag" => uv[1].x = 0.34,
            "nonmonotone-polygon" => uv[1].x = 0.30 + 0.02 * 2.99 / 3.,
            _ => {}
        }
        let (code, bound) = image_code(sphere_bezier_image(&sphere, uv, xyz, tolerance));
        let sweep = sweep_code(sphere_bezier_sweep(&sphere, uv, xyz));
        print!("{key}\t{code}\t{sweep}\t{tolerance:.17e}\t{bound:.17e}");
        write_controls(&uv);
        write_controls(&xyz);
        println!();
    }

    for key in ["unchanged-chain", "zigzag-chain", "turn-at-joint", "collapsed-handle", "off-refit", "bad-shape"] {
        let points = if key == "off-refit" {
            vec![Point2::new(0.30, 0.5), Point2::new(0.32, 0.5)]
        } else {
            vec![Point2::new(0.30, 0.995), Point2::new(0.32, 0.996), Point2::new(0.33, 0.997)]
        };
        let (mut uv, xyz) = chains(&k, &sphere, &points);
        let tolerance = match key {
            "turn-at-joint" | "collapsed-handle" => 1.,
            "off-refit" => 0.001,
            _ => 0.01,
        };
        match key {
            "zigzag-chain" => {
                let q = uv[3];
                uv[2].x = q.x - 0.06;
                uv[4].x = q.x + 0.06 * (uv[4].y - q.y) / (q.y - uv[2].y);
            }
            "turn-at-joint" => uv[2..=4].iter_mut().for_each(|p| p.x -= 0.03),
            "collapsed-handle" => uv[1] = Vec3::new(uv[0].x - 0.005, uv[0].y, 0.),
            "off-refit" => uv[1].x = 0.34,
            "bad-shape" => { uv.pop(); }
            _ => {}
        }
        let before = uv.clone();
        let (code, count, bound) = match fit_monotone_sweep(&k, &sphere, &mut uv, &xyz, tolerance)? {
            Ok(fit) => (0, fit.refitted, fit.bound),
            Err(SweepRefusal::Off(_)) => (1, 0, 0.),
            Err(SweepRefusal::TurnsBack) => (2, 0, 0.),
            Err(SweepRefusal::Degenerate) => (3, 0, 0.),
            Err(SweepRefusal::Shape) => (4, 0, 0.),
        };
        print!("{key}\t{code}\t{count}\t{tolerance:.17e}\t{bound:.17e}\t{}\t{}", before.len(), xyz.len());
        write_controls(&before);
        write_controls(&xyz);
        write_controls(&uv);
        println!();
    }
    Ok(())
}
