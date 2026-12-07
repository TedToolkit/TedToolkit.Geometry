// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the support pairs and sign matrix from blend/fillet_exact/rational.rs.

use solidcore::{Kernel, Vec2, Vec3,
    blend::fillet_exact::{BlendQuadric, BlendSpine, ClassInputs, QuadricKind, classify_supports},
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, vector2d::Point2}, math::Point3,
    nurbs::b_spline_surface::SurfParamType, surface::{cone::Cone, plane::Plane, sphere::Sphere, surface::Surface}};
use std::{error::Error, f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4, TAU}};
use super::conical_apex_and_torus_offset::emit;

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let radius = 0.125;
    let tolerance = 1e-7;
    for (name, offsets, node, centres) in pairs() {
        let mut index = 0;
        for swapped in [false, true] {
            let offsets = if swapped { [offsets[1], offsets[0]] } else { offsets };
            for sides in [[1., 1.], [1., -1.], [-1., 1.], [-1., -1.]] {
                for toward in [1., -1.] {
                    let signed = sides.map(|s| -radius * toward * s);
                    let faces = [0, 1].map(|i| BlendQuadric { side: sides[i], ..offsets[i] }.offset(-signed[i], tolerance));
                    let (first, uv_a) = make_support(&kernel, faces[0])?;
                    let (second, uv_b) = make_support(&kernel, faces[1])?;
                    let blend = classify_supports(&kernel, [&first, &second], &ClassInputs {
                        uv: [uv_a, uv_b], offsets: signed, centre: centres[0], tol: tolerance,
                        ball_on_collapsed: false, radii_can_change: false,
                    })?;
                    if blend.spine != BlendSpine::NodalQuartic || blend.point.distance(node) > tolerance ||
                        blend.faces.map(|q| q.side) != sides || blend.contact != sides.map(|s| toward * s) {
                        return Err(format!("{name}-{index}: {blend:?}").into());
                    }
                    emit_round(&format!("{name}-{index}"), &blend, signed, &centres)?;
                    index += 1;
                }
            }
        }
    }
    conic_sections(&kernel, radius, tolerance)
}

fn conic_sections(k: &Kernel, radius: f64, tolerance: f64) -> Result<(), Box<dyn Error>> {
    let cone = BlendQuadric { kind: QuadricKind::Cone, dir: Vec3::Z, angle: FRAC_PI_4, ..Default::default() };
    let plane = |point, dir| BlendQuadric { kind: QuadricKind::Plane, point, dir, ..Default::default() };
    for (kind, section, centres) in [
        ("hyperbola", plane(Vec3::X, Vec3::X), [-1.1_f64, -0.55, 0., 0.55, 1.1]
            .map(|t| Point3::new(1., t.sinh(), t.cosh()))),
        ("parabola", plane(Vec3::Z, Vec3::new(-FRAC_1_SQRT_2, 0., FRAC_1_SQRT_2)), [-1.4, -0.7, 0., 0.7, 1.4]
            .map(|y| Point3::new((y * y - 1.) * 0.5, y, (y * y + 1.) * 0.5))),
        ("full-ellipse", plane(Vec3::Z * 2., Vec3::new(-0.5, 0., 1.).unitize()?), [0., 0.25, 0.5, 0.75, 0.]
            .map(|f| {
                let (s, c) = (0.2 + f * TAU).sin_cos();
                let x = (4. + 8. * c) / 3.;
                Point3::new(x, 4. * s / 3_f64.sqrt(), 2. + x * 0.5)
            })),
    ] {
        for swapped in [false, true] {
            let offsets = if swapped { [cone, section] } else { [section, cone] };
            let signed = [-radius, -radius];
            let [a, b] = offsets.map(|q| q.offset(radius, tolerance));
            let (first, uv_a) = make_support(k, a)?;
            let (second, uv_b) = make_support(k, b)?;
            let blend = classify_supports(k, [&first, &second], &ClassInputs {
                uv: [uv_a, uv_b], offsets: signed, centre: centres[0], tol: tolerance,
                ball_on_collapsed: false, radii_can_change: false,
            })?;
            if blend.spine != BlendSpine::Conic {
                return Err(format!("{kind}: {blend:?}").into());
            }
            emit_round(&format!("{kind}-{}", u8::from(swapped)), &blend, signed, &centres)?;
        }
    }
    Ok(())
}

fn emit_round(name: &str, blend: &solidcore::blend::fillet_exact::ExactBlend, signed: [f64; 2], centres: &[Point3; 5]) -> Result<(), Box<dyn Error>> {
    let radius = blend.radius;
    let mut row = vec![blend.point.x, blend.point.y, blend.point.z, radius, 1e-7];
    for (face, offset) in blend.faces.into_iter().zip(signed) {
        let kind = match face.kind {
            QuadricKind::Plane => 0., QuadricKind::Cylinder => 1., QuadricKind::Cone => 2., QuadricKind::Sphere => 3.,
            _ => unreachable!(),
        };
        row.extend([kind, face.point.x, face.point.y, face.point.z, face.dir.x, face.dir.y, face.dir.z,
            face.radius, face.angle, face.side, offset]);
    }
    for center in centres {
        let a = blend.faces[0].foot(*center).ok_or("missing first quadric foot")?;
        let b = blend.faces[1].foot(*center).ok_or("missing second quadric foot")?;
        let middle = *center + ((a - *center) + (b - *center)).unitize()? * radius;
        if (a.distance(*center) - radius).abs() > 1e-12 || (b.distance(*center) - radius).abs() > 1e-12 {
            return Err(format!("{name}: point outside an offset").into());
        }
        for p in [*center, a, b, middle] { row.extend([p.x, p.y, p.z]); }
    }
    emit(name, row);
    Ok(())
}

fn make_support(k: &Kernel, q: BlendQuadric) -> Result<(Surface, Point2), Box<dyn Error>> {
    let axis = if q.kind == QuadricKind::Sphere { Vec3::Z } else { q.dir };
    let seed = if axis.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let x = (seed - axis * seed.dot(axis)).unitize()?;
    let origin = if q.kind == QuadricKind::Cone { q.point + axis } else { q.point };
    let frame = Axis2Placement::new(origin, x, axis.cross(x));
    let mut surface = match q.kind {
        QuadricKind::Plane => Surface::from(Plane::new(origin, x, axis.cross(x), Vec2::new(1., 1.),
            &Extent2d::from_bounds(-10., 10., -10., 10.))),
        QuadricKind::Sphere => Surface::from(Sphere::create_canonical(k, &frame, q.radius)?),
        QuadricKind::Cylinder => Surface::from(Cone::create_canonical_cylinder(k, &frame, q.radius)?),
        QuadricKind::Cone => Surface::from(Cone::create_canonical_with_semi_angle(k, &frame, q.angle.tan(),
            q.angle.to_degrees(), Some(6.), false, false)?),
        _ => unreachable!(),
    };
    if q.side < 0. { surface.reverse(k, SurfParamType::U)?; }
    let uv = surface.natural_uv_domain_with_nurb(k)?.mid();
    Ok((surface, uv))
}

fn pairs() -> [(&'static str, [BlendQuadric; 2], Point3, [Point3; 5]); 4] {
    let cylinder = |point, dir, radius| BlendQuadric { kind: QuadricKind::Cylinder, point, dir, radius, ..Default::default() };
    let sphere = |point, radius| BlendQuadric { kind: QuadricKind::Sphere, point, radius, ..Default::default() };
    let cone = BlendQuadric { kind: QuadricKind::Cone, dir: Vec3::Z, angle: FRAC_PI_4, ..Default::default() };
    let samples = |a: f64, b: f64| [a, a + (b - a) * 0.25, (a + b) * 0.5, a + (b - a) * 0.75, b];
    [
        ("sphere-cylinder", [sphere(Point3::new(-2., 0., 0.), 4.), cylinder(Point3::ZERO, Vec3::Z, 2.)],
            Point3::new(2., 0., 0.), samples(0.4, 1.2).map(|phi| {
                let x = 2. * phi.cos();
                Point3::new(x, 2. * phi.sin(), (8. - 4. * x).sqrt())
            })),
        ("sphere-cone", [sphere(Point3::new(-2., 0., 6.), 32_f64.sqrt()), cone], Point3::new(2., 0., 2.),
            samples(2.6, 3.4).map(|z| {
                let x = -0.5 * z * z + 3. * z - 2.;
                Point3::new(x, (z * z - x * x).sqrt(), z)
            })),
        ("cylinder-cone", [cylinder(Point3::new(1., 0., 3.), Vec3::Y, 2_f64.sqrt()), cone], Point3::new(2., 0., 2.),
            samples(-FRAC_PI_4 + 0.3, -FRAC_PI_4 + 0.9).map(|phi| {
                let x = 1. + 2_f64.sqrt() * phi.cos();
                let z = 3. + 2_f64.sqrt() * phi.sin();
                Point3::new(x, (z * z - x * x).sqrt(), z)
            })),
        ("cone-cone", [cone, BlendQuadric { point: Point3::new(2., -4., 2.), dir: Vec3::new(-0.5, FRAC_1_SQRT_2, 0.5), ..cone }],
            Point3::new(2., 0., 2.), samples(1.6, 1.64).map(|t| {
                let c = 2. * 2_f64.sqrt();
                let y = 4. * (c - t * t) / (t * t * t - c);
                let l = 4. + t * y;
                let h = y * y / l;
                Point3::new(0.5 * (l - h), y, 0.5 * (l + h))
            })),
    ]
}
