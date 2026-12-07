use solidcore::{eval::SurfaceEval, Vec3};
use solidcore_ops::sweep::{sweep_placed, Curve, SweepFrame};
use solidcore_record::brep::{Face, Surface};
use std::f64::consts::{FRAC_PI_2 as Q, TAU};

const O: [f64; 3] = [0.; 3];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];

pub(super) fn run() {
    let orbit = [arc(O, Z, X, 4., 0., Q)];
    let bent = [line(O, [4., 0., 0.]), arc([4., 2., 0.], Z, [0., -1., 0.], 2., 0., Q)];
    let spine = [line(O, [4., 0., 0.])];
    let disc = [arc(O, X, Y, 0.5, 0., TAU)];
    let axial = [line([2., 0., 0.], [2., 0., 3.])];
    let angled = [line([1.5, 0., 0.], [2.5, 0., 2.])];
    let meridian = [arc(O, [0., -1., 0.], X, 1., -0.5, 0.6)];
    let tube = [arc([3., 0., 0.], [0., -1., 0.], X, 0.75, 0.2, 1.4)];
    let free = [Curve::Nurbs { degree: 3, points: vec![
        [3., 0., 0., 1.], [3.5, 0., 0.45, 1.], [2.6, 0., 0.72, 1.], [3.2, 0., 1.2, 1.],
    ], knots: vec![0., 0., 0., 0., 1., 1., 1., 1.] }];
    for (name, section, path, cap) in [
        ("linear-cylinder", disc.as_slice(), spine.as_slice(), true),
        ("bent-tube", &disc, &bent, true),
        ("orbit-cylinder", &axial, &orbit, false),
        ("orbit-cone", &angled, &orbit, false),
        ("orbit-sphere", &meridian, &orbit, false),
        ("orbit-torus", &tube, &orbit, false),
        ("orbit-free", &free, &orbit, false),
    ] {
        let (body, _, _) = sweep_placed(section, path, SweepFrame::Follow, cap).unwrap();
        let (record, _) = body.to_record().unwrap();
        let mut labels = record.faces.iter().filter_map(|face| match &face.surface {
            Surface::Cylinder { radius, .. } => Some([1., *radius, 0.]),
            Surface::Cone { radius_at_origin, half_angle: 0., .. } => Some([1., *radius_at_origin, 0.]),
            Surface::Cone { radius_at_origin, half_angle, .. } => Some([2., *radius_at_origin, half_angle.abs()]),
            Surface::Sphere { radius, .. } => Some([3., *radius, 0.]),
            Surface::Torus { major_radius, minor_radius, .. } => Some([4., *major_radius, *minor_radius]),
            _ => None,
        }).collect::<Vec<_>>();
        labels.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        super::row(&format!("sweep-support-{name}"), std::iter::once(labels.len() as f64).chain(labels.into_iter().flatten()));
        let torus = match name {
            "bent-tube" => Some(([4., 2., 0.], 2., 0.5)),
            "orbit-torus" => Some((O, 3., 0.75)),
            _ => None,
        };
        if let Some((origin, major, minor)) = torus {
            let err = record.faces.iter().map(|face| torus_error(face, origin, major, minor)).fold(f64::INFINITY, f64::min);
            super::row(&format!("sweep-support-witness-{name}"), origin.into_iter().chain([major, minor, err]));
        }
    }
}

fn arc(center: [f64; 3], axis: [f64; 3], reference: [f64; 3], radius: f64, start: f64, end: f64) -> Curve {
    Curve::Arc { center, axis, reference, radius, start, end }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn torus_error(face: &Face, origin: [f64; 3], major: f64, minor: f64) -> f64 {
    let form = solidcore_convert::surface(face.parameters()).unwrap();
    let eval = SurfaceEval::new(&form).unwrap();
    let [[u0, u1], [v0, v1]] = face.domain;
    let mut error = 0_f64;
    for i in 0..=8 {
        for j in 0..=8 {
            let (point, _, _) = eval.derivs(u0 + (u1 - u0) * f64::from(i) / 8., v0 + (v1 - v0) * f64::from(j) / 8.).unwrap();
            let p = point - Vec3::from_array(origin);
            error = error.max(((p.x.hypot(p.y) - major).hypot(p.z) - minor).abs());
        }
    }
    error
}
