use solidcore::{Kernel, Vec3};
use solidcore::curve::{crv_in_volume::CrvInVolume, curve::Curve};
use solidcore::geom::{transform::Transform, vector2d::Vec2};
use solidcore::nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface,
    b_spline_surface_n_lib::p2::EvaluateFlags, crv_basic, math::CPoint, srf_basic};
use solidcore::surface::{bend_volume::BendVolume, srf_in_volume::SrfInVolume, surface::Surface,
    twist_volume::TwistVolume, unbend_volume::UnbendVolume, volume::{EvalOptions, Volume, VolumeKind}};

pub(super) fn run() {
    let k = Kernel::default();
    let affine = affine_volume(false);
    let p = Vec3::new(1.5, -2., 0.6);
    let (jet, inverse) = {
        let jet = affine.evaluate(p, 1, &EvalOptions::default()).unwrap();
        let inverse = affine.inv_evaluate_point(&k, jet[0], Some(p), None, true).unwrap().points;
        (jet, inverse)
    };
    super::row("affine-volume-jet", [jet[0], jet[4], jet[2], jet[1]].into_iter().chain(inverse).flat_map(coords));

    for name in ["affine", "twist", "tilted", "bend", "unbend", "chain", "nonlinear"] {
        let (volume, in_model) = map(name);
        let controls = (0..3).map(|i| make_control(curve_point(name, i as f64), 1. + 0.4 * i as f64)).collect();
        let curve = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 2,
            vec![0., 0., 0., 1., 1., 1.]).unwrap(), 3, false));
        let embedded = CrvInVolume::new(curve, !in_model, volume, 0, 0).unwrap();
        let exact = embedded.make_exact_b_spline_if_possible_with(&k).unwrap();
        let values = [0.13, 0.59, 0.91].into_iter().flat_map(|t| {
            embedded.evaluate(&k, t, 2, false, false).unwrap().into_iter().flat_map(coords)
        });
        super::row(&format!("exact-volume-curve-{name}"), [f64::from(exact.is_some())].into_iter().chain(values));
    }

    for name in ["affine", "twist", "tilted", "bend", "unbend"] {
        let (volume, in_model) = map(name);
        let rows = (0..3).map(|i| (0..3).map(|j| {
            let (u, v) = (i as f64, j as f64);
            make_control(surface_point(name, u, v), 1. + 0.25 * u + 0.13 * v)
        }).collect()).collect();
        let srf = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(rows, 2, 2,
            vec![1., 1., 1., 4., 4., 4.], vec![-1., -1., -1., 1., 1., 1.]).unwrap(), false));
        let embedded = SrfInVolume::new(&k, srf, !in_model, volume, 0, 0).unwrap();
        let exact = embedded.make_exact_b_spline_if_possible_with(&k).unwrap();
        let values = [(1.3, -0.6), (2.5, 0.), (3.6, 0.45)].into_iter().flat_map(|(u, v)| {
            let jet = embedded.evaluate(&k, Vec2::new(u, v), 2, 2,
                EvaluateFlags { only_upper_half: true, non_zero_tangents: false, ..EvaluateFlags::default() }).unwrap();
            [jet[0][0], jet[0][1], jet[0][2], jet[1][0], jet[1][1], jet[2][0]].into_iter().flat_map(coords)
        });
        super::row(&format!("exact-volume-surface-{name}"), [f64::from(exact.is_some())].into_iter().chain(values));
    }
}

fn affine_volume(rigid: bool) -> Volume {
    let (x, y, z) = if rigid {
        (Vec3::Y, -Vec3::X, Vec3::Z)
    } else {
        (Vec3::new(1.5, 0.2, -0.1), Vec3::new(0.45, 2., 0.25), Vec3::new(0.1, 0., 0.75))
    };
    Volume::new(VolumeKind::Transform(Transform::new(Vec3::new(2., -1., 0.5), x, y, Some(z))))
}

fn map(name: &str) -> (Volume, bool) {
    let make_twist = |origin, axis| TwistVolume::create(origin, axis, Vec3::X, 6., 1e-4);
    match name {
        "affine" => (affine_volume(false), false),
        "tilted" => (make_twist(Vec3::new(3., -2., 1.5), Vec3::new(0., 0.6, 0.8)), true),
        "bend" => (BendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4), false),
        "unbend" => (UnbendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4), false),
        "chain" => {
            let mut chain = affine_volume(true);
            chain.add_next_map(make_twist(Vec3::ZERO, Vec3::Z), 2).unwrap();
            (chain, false)
        }
        _ => (make_twist(Vec3::ZERO, Vec3::Z), false),
    }
}

fn curve_point(name: &str, i: f64) -> Vec3 {
    let x = 1.5 + 0.7 * i;
    let y = 0.2 + 0.23 * i * i;
    match name {
        "tilted" => tilt(Vec3::new(x, y, 1.25)),
        "bend" => Vec3::new(x, 0.5, 1.25),
        "unbend" => Vec3::new(x, 0.5 * x, 1.25),
        "nonlinear" => Vec3::new(x, y, if i == 1. {1.25 + 1e-8} else {1.25}),
        _ => Vec3::new(x, y, 1.25),
    }
}

fn surface_point(name: &str, i: f64, j: f64) -> Vec3 {
    let x = 1.5 + 0.7 * i + 0.08 * j;
    let y = 0.2 + 0.23 * j * j + 0.04 * i * j;
    let z = 1.25 + 0.5 * j + 0.03 * i * j;
    match name {
        "tilted" => tilt(Vec3::new(x, y, 1.25)),
        "bend" => Vec3::new(x, 0.5, z),
        "unbend" => Vec3::new(x, 0.5 * x, z),
        "affine" => Vec3::new(x, y, z),
        _ => Vec3::new(x, y, 1.25),
    }
}

fn tilt(p: Vec3) -> Vec3 {
    Vec3::new(3. + p.x, -2. + 0.8 * p.y + 0.6 * p.z, 1.5 - 0.6 * p.y + 0.8 * p.z)
}

fn make_control(p: Vec3, weight: f64) -> CPoint {
    CPoint::new(p.x * weight, p.y * weight, p.z * weight, weight)
}

fn coords(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
