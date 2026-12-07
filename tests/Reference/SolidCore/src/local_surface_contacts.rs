use solidcore::{
    Kernel, Result,
    curve::{curve::Curve, line::Line},
    geom::{extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2},
    math::Vec3,
    nurbs::{
        b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::{CPoint, NOW}, srf_basic,
    },
    surface::surface::Surface,
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let plane = Surface::from(BSplineSurface::create_bilinear_surface(
        Vec3::ZERO, Vec3::new(2., 0., 0.), Vec3::new(0., 3., 0.), Vec3::new(2., 3., 0.))?);
    let valley = parabolic(false)?;
    let rational = parabolic(true)?;
    let domain = Extent2d::from_bounds(0., 0., 1., 1.);
    let narrower = Extent2d::from_bounds(0.1, 0.1, 0.4, 0.9);
    let wide = Extent1d::from_min_max(-10., 10.);
    let short = Extent1d::from_min_max(0., 0.5);

    for (name, surface, uv_bounds, origin, direction, interval, seed, accuracy) in [
        ("plane", &plane, domain, Vec3::new(1., 1.5, -2.), Vec3::Z, wide, Vec2::new(0.4, 0.4), 1e-9),
        ("non-unit", &plane, domain, Vec3::new(1., 1.5, -2.), 2. * Vec3::Z, wide, Vec2::new(0.4, 0.4), 1e-9),
        ("off-window", &plane, domain, Vec3::new(1., 1.5, -2.), Vec3::Z, short, Vec2::new(0.4, 0.4), 1e-9),
        ("off-patch", &plane, narrower, Vec3::new(1., 1.5, -2.), Vec3::Z, wide, Vec2::new(0.4, 0.4), 1e-9),
        ("left-root", &valley, domain, Vec3::new(0., 0.3, 0.04), Vec3::X, wide, Vec2::new(0.2, 0.4), 1e-11),
        ("right-root", &valley, domain, Vec3::new(0., 0.3, 0.04), Vec3::X, wide, Vec2::new(0.8, 0.4), 1e-11),
        ("near-tangent", &valley, domain, Vec3::new(0., 0.3, -1.5e-7), Vec3::X, wide, Vec2::new(0.5, 0.3), 1e-11),
        ("near-tangent-skew", &valley, domain, Vec3::new(0., 0.3, -1.5e-7), Vec3::X, wide, Vec2::new(0.53, 0.35), 1e-11),
        ("tangent-miss", &valley, domain, Vec3::new(0., 0.3, -2e-5), Vec3::X, wide, Vec2::new(0.5, 0.3), 1e-11),
        ("rational", &rational, domain, rational.evaluate_point(&kernel, Vec2::new(0.31, 0.37))? + Vec3::Z,
            -Vec3::Z, wide, Vec2::new(0.62, 0.4), 1e-11),
    ] {
        let hit = surface.local_line_intersect(&kernel, &uv_bounds, origin, direction, &interval, 1e-6, accuracy, seed)?;
        print!("line-{name}\t{}", u8::from(hit.found));
        if hit.found {
            for item in [hit.t, hit.uv.x, hit.uv.y, hit.point.x, hit.point.y, hit.point.z,
                hit.normal.x, hit.normal.y, hit.normal.z, hit.deviation] {
                print!("\t{item:.17e}");
            }
        }
        println!();
    }

    let mut parabola = vec![CPoint::new(0., 0.6, 0.21, NOW), CPoint::new(0.5, 0.6, -0.29, NOW),
        CPoint::new(1., 0.6, 0.21, NOW)];
    let build_curve = |points| -> Result<Curve> {
        Ok(Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(points, 2, vec![0., 0., 0., 1., 1., 1.])?, 3, false)))
    };
    let crossings = build_curve(parabola.clone())?;
    for p in &mut parabola {
        p.z += 0.04000015;
    }
    let close = build_curve(parabola)?;
    let unit = Extent1d::from_min_max(0., 1.);
    let bounded = Extent1d::from_min_max(0., 0.1);
    let line = Curve::from(Line::infinite(Vec3::new(0., 0.3, 0.04), Vec3::X, 3, false));
    for (name, surface, curve, limits, seed_t, seed_uv) in [
        ("left", &plane, &crossings, unit, 0.2, Vec2::new(0.15, 0.3)),
        ("right", &plane, &crossings, unit, 0.8, Vec2::new(0.45, 0.3)),
        ("no-local-root", &plane, &crossings, bounded, 0.08, Vec2::new(0.04, 0.2)),
        ("near-tangent", &plane, &close, unit, 0.5, Vec2::new(0.25, 0.2)),
        ("near-tangent-skew", &plane, &close, unit, 0.53, Vec2::new(0.24, 0.3)),
        ("line-fallback", &valley, &line, wide, 0.18, Vec2::new(0.18, 0.45)),
    ] {
        let result = surface.local_curve_intersect(&kernel, &domain, curve, &limits, 1e-6, seed_uv, seed_t)?;
        print!("curve-{name}\t{}", u8::from(result.is_some()));
        if let Some(hit) = result {
            let p = surface.evaluate_point(&kernel, hit.uv)?;
            for item in [hit.t, hit.uv.x, hit.uv.y, p.x, p.y, p.z, hit.deviation] {
                print!("\t{item:.17e}");
            }
        }
        println!();
    }
    Ok(())
}

fn parabolic(weighted: bool) -> Result<Surface> {
    let controls = [0.25, -0.25, 0.25].into_iter().enumerate().map(|(i, z)| {
        let x = i as f64 / 2.;
        let w = if weighted && i == 1 { 1.7 } else { 1.0 };
        [0., 1.].into_iter().map(|y| CPoint::new(x * w, y * w, z * w, w)).collect()
    }).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(
        srf_basic::Surface::new(controls, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, weighted)))
}
