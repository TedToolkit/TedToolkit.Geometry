use solidcore::{Kernel, Vec3};
use solidcore::curve::{crv_in_volume::CrvInVolume, curve::Curve, ellipse::{Ellipse, EllipseOptions}, line::Line};
use solidcore::geom::{extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2};
use solidcore::surface::{
    bend_volume::BendVolume, cone::Cone, plane::p1::Plane, srf_in_volume::SrfInVolume,
    surface::Surface, unbend_volume::UnbendVolume, volume::EvalOptions,
};

pub(super) fn run() {
    let kernel = Kernel::default();
    let bend = || BendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4);
    let unbend = || UnbendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4);
    for (name, a, b) in [("bend-arc", 0.5, 3.25), ("bend-reverse", 3.25, 0.5), ("bend-zero", -0.75, 1.5)] {
        let curve = Curve::from(Line::from_points(Vec3::new(2.2, a, 1.25), Vec3::new(2.2, b, 1.25), 3));
        let image = CrvInVolume::new(curve, true, bend(), 0, 0).unwrap();
        capture_curve(&kernel, name, &image);
    }
    for (name, start, end) in [("unbend-line", 0.35_f64, 1.2_f64), ("unbend-cut", 2.7, 3.4)] {
        let curve = Curve::from(Ellipse::new_circle(&kernel, Vec3::new(0., 0., 1.25), Vec3::X, Vec3::Y,
            Extent1d::from_min_max(start.to_degrees(), end.to_degrees()), 2.2, &EllipseOptions::default()).unwrap());
        let image = CrvInVolume::new(curve, true, unbend(), 0, 0).unwrap();
        capture_curve(&kernel, name, &image);
    }
    for (name, z) in [("bend-cylinder", 0.), ("bend-cylinder-shift", -1.25)] {
        let rectangle = Extent2d::from_bounds(0.5, z, 3.25, z + 2.5);
        let surface = Surface::from(Plane::new(Vec3::new(2.2, 0., 0.), Vec3::Y, Vec3::Z,
            Vec2::new(1., 1.), &rectangle));
        let image = SrfInVolume::new(&kernel, surface, true, bend(), 0, 0).unwrap();
        capture_surface(&kernel, name, &image);
    }
    let cylinder = Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2.2,
        0.35_f64.to_degrees(), 1.2_f64.to_degrees(), 2.5, false, false, false);
    let image = SrfInVolume::new(&kernel, Surface::from(cylinder), true, unbend(), 0, 0).unwrap();
    capture_surface(&kernel, "unbend-plane", &image);

    // Evaluate both sheets of the polar branch, including its signed one-sided limits.
    let map = unbend();
    for (name, sense) in [("forward", 1.), ("reverse", -1.)] {
        let mut values = Vec::new();
        for angle in [2.7_f64, 3.1, 3.2, 3.4] {
            let (sin, cos) = angle.sin_cos();
            for v in [-1., 0., 1.] {
                let p = Vec3::new(2.2 * cos, sense * 2.2 * sin, 1.25 + sense * v);
                values.extend(coords(map.evaluate(p, 0, &EvalOptions::default()).unwrap()[0]));
            }
        }
        for side in [sense, -sense] {
            for v in [-1., 0., 1.] {
                let p = Vec3::new(-2.2, side * 0., 1.25 + sense * v);
                values.extend(coords(map.evaluate(p, 0, &EvalOptions::default()).unwrap()[0]));
            }
        }
        super::row(&format!("analytic-volume-cut-{name}"), values);
    }
}

fn capture_curve(k: &Kernel, name: &str, image: &CrvInVolume) {
    let exact = image.make_exact_b_spline_if_possible_with(k).unwrap();
    let mut data = vec![f64::from(exact.is_some())];
    let domain = image.natural_interval();
    for t in [0., 0.25, 0.5, 0.75, 1.] {
        let parameter = domain.evaluate(t);
        data.extend(coords(image.curve().evaluate_point(k, parameter).unwrap()));
        data.extend(coords(image.evaluate_point(k, parameter).unwrap()));
    }
    if let Some(exact) = exact {
        let domain = exact.natural_interval();
        for t in [0., 0.25, 0.5, 0.75, 1.] {
            data.extend(coords(exact.evaluate_point(k, domain.evaluate(t)).unwrap()));
        }
    }
    super::row(&format!("analytic-volume-{name}"), data);
}

fn capture_surface(k: &Kernel, name: &str, image: &SrfInVolume) {
    let exact = image.make_exact_b_spline_if_possible_with(k).unwrap();
    let mut data = vec![f64::from(exact.is_some())];
    let domain = image.natural_uv_domain();
    for (u, v) in [(0., 0.), (0., 1.), (1., 0.), (1., 1.), (0.35, 0.65)] {
        let uv = Vec2::new(domain.u_interval().evaluate(u), domain.v_interval().evaluate(v));
        data.extend(coords(image.surface().evaluate_point(k, uv).unwrap()));
        data.extend(coords(image.evaluate_point(k, uv).unwrap()));
    }
    if let Some(exact) = exact {
        let domain = exact.natural_uv_domain_with_nurb(k).unwrap();
        for (u, v) in [(0., 0.), (0., 1.), (1., 0.), (1., 1.), (0.35, 0.65)] {
            let uv = Vec2::new(domain.u_interval().evaluate(u), domain.v_interval().evaluate(v));
            data.extend(coords(exact.evaluate_point(k, uv).unwrap()));
        }
    }
    super::row(&format!("analytic-volume-{name}"), data);
}

fn coords(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
