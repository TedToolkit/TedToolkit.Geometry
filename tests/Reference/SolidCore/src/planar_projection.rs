use solidcore::{
    Kernel, Result,
    curve::{curve::Curve, line::Line},
    geom::{extent1d::Extent1d, extent2d::Extent2d, extent3d::Extent3d, vector2d::Vec2},
    math::Vec3,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::CPoint, srf_basic},
    surface::plane::Plane,
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    let plane = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &unit);
    let line_range = Extent1d::from_min_max(2., 6.);
    for (name, a, b, tolerance, keep) in [
        ("line-clipped", [-0.5, 0.5, 0.02], [1.5, 0.5, 0.02], 1e-5, true),
        ("line-inside", [0.2, 0.3, 0.01], [0.8, 0.7, 0.02], 0.03, false),
        ("line-miss", [-0.8, 0.7, 0.02], [-0.2, 0.7, 0.02], 1e-5, true),
        ("line-degenerate", [0.25, 0.3, 0.02], [0.25, 0.3, 0.15], 1e-5, true),
    ] {
        let mut line = Line::create_line_segment(3, vec(a), vec(b), None)?;
        line.edit_parameterization(&line_range)?;
        emit_drop(name, &kernel, &plane, &unit, Curve::from(line), line_range, tolerance, keep)?;
    }

    for (name, outside, range, tolerance, keep) in [
        ("rational", false, Extent1d::from_min_max(0., 1.), 1e-4, true),
        ("rational-subinterval", false, Extent1d::from_min_max(0.2, 0.8), 1e-4, true),
        ("rational-far", false, Extent1d::from_min_max(0., 1.), 1e-4, false),
        ("rational-clamped", true, Extent1d::from_min_max(0., 1.), 0.01, true),
    ] {
        let middle_u = if outside { -0.003 } else { 0.35 };
        let controls = [
            [0.15, 0.2, 0.04, 0.8], [middle_u, 0.8, -0.015, 1.35],
            [0.65, 0.3, 0.025, 1.1], [0.85, 0.7, 0.01, 0.9],
        ].into_iter().map(|[x, y, z, w]| CPoint::new(x * w, y * w, z * w, w)).collect();
        let curve = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 3,
            vec![0., 0., 0., 0., 1., 1., 1., 1.])?, 3, true);
        emit_drop(name, &kernel, &plane, &unit, Curve::from(curve), range, tolerance, keep)?;
    }

    for (name, v0, shear, twist, cubic) in [
        ("orthogonal-cubic", 4., 0.0, 0.0, true),
        ("small-shear", 4., 3.2e-8, 0.0, false),
        ("negative-domain", -5., 3.2e-8, 0.0, false),
        ("large-shear", 0., 1e-3, 0.0, false),
        ("twisted", 0., 0.0, 0.4, false),
    ] {
        let domain = Extent2d::from_bounds(2., v0, 3., v0 + 1.);
        let degree = if cubic { 3 } else { 1 };
        let controls = (0..=degree).map(|i| {
            let u = i as f64 / degree as f64;
            (0..=degree).map(|j| {
                let v = j as f64 / degree as f64;
                CPoint::new(2. * u + 40. * shear * v, 40. * v, twist * u * v, 1.)
            }).collect()
        }).collect();
        let knots = |lo, hi| [vec![lo; degree + 1], vec![hi; degree + 1]].concat();
        let spline = BSplineSurface::from_nurb(srf_basic::Surface::new(controls, degree, degree,
            knots(2., 3.), knots(v0, v0 + 1.))?, false);
        let result = Plane::is_nurb_surface_plane(&kernel, &spline, 1.)?;
        print!("recognition-{name}\t{}", u8::from(result.is_some()));
        if let Some(plane) = result {
            let ds = plane.evaluate(domain.min(), 1, 1, true)?;
            for value in [plane.position().origin(), ds[1][0], ds[0][1], ds[0][0],
                plane.evaluate_point(domain.max())] {
                emit([value.x, value.y, value.z]);
            }
        }
        println!();
    }
    coverage(&plane);
    Ok(())
}

fn coverage(unit: &Plane) {
    let domain = Extent2d::from_bounds(-1., -2., 1.5, 8.);
    let scaled = Plane::new(Vec3::Z, Vec3::X, Vec3::Y, Vec2::new(2., 0.5), &domain);
    let unit_domain = Extent2d::from_bounds(0., 0., 1., 1.);
    let tilted = Plane::new(Vec3::ZERO, Vec3::new(1., 1., 0.), Vec3::Z, Vec2::new(1., 1.), &unit_domain);
    let far_domain = Extent2d::from_bounds(-10., -10., 10., 10.);
    let far = Plane::new(Vec3::new(1e6, 1e6, 0.), Vec3::X, Vec3::Y, Vec2::new(1., 1.), &far_domain);
    let nearly_domain = Extent2d::from_bounds(0., -1e7, 10., 1e7);
    let nearly = Plane::new(Vec3::ZERO, Vec3::X, Vec3::new(1e-13, 1., 0.), Vec2::new(1., 1.), &nearly_domain);
    for (name, plane, lo, hi) in [
        ("inside", &scaled, [-1., 0., -5.], [2.5, 3., 7.]),
        ("outside", &scaled, [-1., -1.25, 0.], [2., 3., 1.]),
        ("tilted", &tilted, [0.05, 0.05, 0.4], [0.3, 0.3, 0.6]),
        ("far", &far, [1e6 - 1., 1e6 - 1., 0.], [1e6 + 1., 1e6 + 1., 0.]),
        ("nearly-square", &nearly, [0., 1e6, 0.], [0., 1e6, 0.]),
        ("touching", unit, [0.25, 0.5, -2.], [1., 0.75, 1.]),
    ] {
        let bracket = plane.box_margin(&Extent3d::from_points(vec(lo), vec(hi)));
        print!("coverage-{name}");
        emit([bracket.lower, bracket.upper]);
        println!();
    }
}

fn emit_drop(name: &str, kernel: &Kernel, plane: &Plane, domain: &Extent2d, curve: Curve,
    interval: Extent1d, tolerance: f64, keep: bool) -> Result<()> {
    let drops = plane.drop_curve(kernel, domain, &curve, &interval, tolerance, keep, false, None)?;
    print!("drop-{name}\t{}", drops.uv_curves.len());
    if let Some(curve) = drops.uv_curves.first() {
        let range = curve.natural_interval();
        emit([range.min(), range.max(), drops.max_drop_to_surf, drops.max_approx_dev]);
        for fraction in [0., 0.3, 0.65, 1.] {
            let point = curve.evaluate_point(kernel, range.evaluate(fraction))?;
            emit([point.x, point.y]);
        }
    }
    println!();
    Ok(())
}

fn vec([x, y, z]: [f64; 3]) -> Vec3 { Vec3::new(x, y, z) }

fn emit<const N: usize>(values: [f64; N]) {
    for item in values {
        print!("\t{item:.17e}");
    }
}
