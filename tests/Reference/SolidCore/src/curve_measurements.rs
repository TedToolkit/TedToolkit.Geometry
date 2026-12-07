use solidcore::{Kernel, Vec3};
use solidcore::curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}, line::Line};
use solidcore::geom::{extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2};
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::query::{curve::closest_point_to_ray,
    deviation::{Deviation, curve_deviation, curve_surface_deviation, distance_deviation}};
use solidcore::surface::{cone::Cone, plane::p1::Plane, surface::Surface};

pub(super) fn run() {
    let k = Kernel::default();
    rays(&k);
    deviations(&k);
}

fn rays(k: &Kernel) {
    let line = Curve::from(Line::create_line_segment(3, Vec3::ZERO, Vec3::X, None).unwrap());
    let natural = line.natural_interval();
    let start = Vec3::new(0.5, 3., 4.);
    write_ray(k, "forward", &line, natural, start, -Vec3::Z * 3.);
    write_ray(k, "away", &line, natural, start, Vec3::Z);
    write_ray(k, "trim", &line, Extent1d::from_min_max(0.2, 0.6), Vec3::new(1.25, 0., 5.), -Vec3::Z);

    let polygon = [Vec3::ZERO, Vec3::new(1., 2., 0.), Vec3::new(2., -0.5, 0.), Vec3::new(3., 1., 0.)];
    let cubic = spline(&polygon, None);
    let sample = cubic.evaluate_point(k, 0.4).unwrap();
    write_ray(k, "cubic", &cubic, cubic.natural_interval(), sample + Vec3::Z * 5., -Vec3::Z);
    let circle = Curve::from(Ellipse::new_circle(k, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent1d::from_min_max(0.2_f64.to_degrees(), 1.4_f64.to_degrees()), 2., &EllipseOptions::default()).unwrap());
    let (sin, cos) = 0.7_f64.sin_cos();
    write_ray(k, "circle", &circle, circle.natural_interval(), Vec3::new(5. * cos, 5. * sin, 4.), -Vec3::Z);
    super::row("curve-ray-invalid", [
        closest_point_to_ray(k, &line, &natural, start, Vec3::ZERO, 1e-8).is_err(),
        closest_point_to_ray(k, &line, &natural, start, Vec3::Z, 0.).is_err(),
    ].map(f64::from));
}

fn write_ray(k: &Kernel, case: &str, curve: &Curve, domain: Extent1d, origin: Vec3, direction: Vec3) {
    let hit = closest_point_to_ray(k, curve, &domain, origin, direction, 1e-8).unwrap().unwrap();
    super::row(&format!("curve-ray-{case}"), [hit.parameter, hit.distance].into_iter()
        .chain(coords(origin)).chain(coords(direction)).chain(coords(hit.point)).chain(coords(hit.on_ray)));
}

fn deviations(k: &Kernel) {
    let a = spline(&[Vec3::ZERO, Vec3::new(10., 0., 0.)], Some(&[2., 2.]));
    let b = spline(&[Vec3::new(0., 5., 0.), Vec3::new(10., 5., 0.)], None);
    write_deviation("parallel", curve_deviation(k, &a, &b, 11).unwrap());
    let points = [Vec3::ZERO, Vec3::new(3., 4., 0.), Vec3::new(7., -2., 0.), Vec3::new(10., 1., 0.)];
    let up = points.map(|p| p + Vec3::Z * 0.0056);
    write_deviation("offset-cubic", curve_deviation(k, &spline(&points, None), &spline(&up, None), 9).unwrap());
    let weights = [1., 1.5, 0.8, 1.];
    write_deviation("rational", curve_deviation(k, &spline(&points, Some(&weights)), &spline(&up, Some(&weights)), 9).unwrap());

    let plane_domain = Extent2d::from_bounds(0., 0., 2., 2.);
    let plane = Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &plane_domain));
    let above = spline(&[Vec3::new(0.5, 0.75, 0.25), Vec3::new(3., 1.25, 1.5)], None);
    write_deviation("plane", curve_surface_deviation(k, &above, &plane, &plane_domain, 6).unwrap());

    let cylinder = Surface::from(Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2., 0., 90., 3.,
        false, false, false));
    let domain = cylinder.natural_uv_domain_with_nurb(k).unwrap();
    let probe = spline(&[Vec3::new(3., 1., 0.5), Vec3::new(4., 2., 2.)], None);
    write_deviation("cylinder", curve_surface_deviation(k, &probe, &cylinder, &domain, 5).unwrap());

    let leaning = spline(&[Vec3::new(0., 5., 0.), Vec3::new(10., 4., 0.)], None);
    let error = distance_deviation(k, &leaning, &a, 5., 11).unwrap();
    super::row("curve-deviation-offset-error", [error.worst].into_iter().chain(coords(error.at)).chain(coords(error.to)));
    super::row("curve-deviation-invalid", [curve_deviation(k, &a, &b, 1).is_err(),
        curve_deviation(k, &a, &b, 10001).is_err(), distance_deviation(k, &a, &b, -1., 4).is_err()].map(f64::from));
}

fn write_deviation(case: &str, data: Deviation) {
    super::row(&format!("curve-deviation-{case}"), [data.max, data.bound.unwrap_or(-1.)].into_iter()
        .chain(coords(data.at)).chain(coords(data.to))
        .chain(data.comb.into_iter().flat_map(|(p, q)| coords(p).into_iter().chain(coords(q)))));
}

fn spline(points: &[Vec3], weights: Option<&[f64]>) -> Curve {
    let degree = points.len() - 1;
    Curve::from(BSplineCurve::create_canonical(&CanonicalData {
        dim: 3, degree, control_points: points, form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &[degree + 1, degree + 1], knots: &[0., 1.],
        knot_type: KnotType::Unspecified, weights, trim: None,
    }).unwrap())
}

fn coords(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
