use solidcore::{
    Kernel, Result,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    intersect::{surface_silhouette::SurfaceSilhouette, surface_tracer::TracePoint},
    math::Vec3,
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net},
    surface::surface::Surface,
};

fn main() -> Result<()> {
    let k = Kernel::default();
    let domain = Extent2d::from_bounds(0., 0., 1., 1.);
    let parabola = wall(&[0.16, -0.24, 0.36])?;
    record(&k, "wall", &parabola, domain, Vec2::new(0.4, 0.61), Vec3::Z, false)?;
    record(&k, "wall-eye", &parabola, domain, Vec2::new(0.25, 0.31), Vec3::new(-0.5025, 0.2, 2.), true)?;

    let mut bowl = Vec::new();
    for i in 0..=2 {
        bowl.push((0..=2).map(|j| CPoint::new(i as f64 / 2., j as f64 / 2.,
            f64::from((i == 2) as u8 + (j == 2) as u8), NOW)).collect());
    }
    let quadratic = vec![0., 0., 0., 1., 1., 1.];
    let bowl = Surface::from(BSplineSurface::from_nurb(
        Net::new(bowl, 2, 2, quadratic.clone(), quadratic)?, false));
    record(&k, "bowl", &bowl, domain, Vec2::new(0.5, 0.5), Vec3::new(1., 2., 3.), false)?;

    // The pin's missed-peak regression, with nonzero transverse partials.
    let hidden = wall(&[0., 0., 2., -3., 2., 0., 0.])?;
    let start = 0.5 - 1. / (2. * 3_f64.sqrt());
    let end = 0.5 + 1. / (2. * 3_f64.sqrt());
    record(&k, "hidden-left", &hidden, domain, Vec2::new(start, 1.), Vec3::Z, false)?;
    record(&k, "hidden-right", &hidden, domain, Vec2::new(end, 1.), Vec3::Z, false)?;
    Ok(())
}

fn wall(x: &[f64]) -> Result<Surface> {
    let degree = x.len() - 1;
    let rows = x.iter().enumerate().map(|(i, &x)| [0., 1.].into_iter()
        .map(|y| CPoint::new(x, y, i as f64 / degree as f64, NOW)).collect()).collect();
    let knots = [vec![0.; x.len()], vec![1.; x.len()]].concat();
    Ok(Surface::from(BSplineSurface::from_nurb(
        Net::new(rows, degree, 1, knots, vec![0., 0., 1., 1.])?, false)))
}

fn record(k: &Kernel, name: &str, surface: &Surface, domain: Extent2d, uv: Vec2, view: Vec3, perspective: bool) -> Result<()> {
    let trace = SurfaceSilhouette::new(k, surface, &domain, perspective, view)?;
    let mut point = TracePoint::new();
    trace.compute_point_values(k, uv, &mut point, None)?;
    let mut site = uv;
    let belongs = trace.does_point_lie_on_curve(k, &mut site, false)?;
    print!("{name}\t{:.17e}\t{:.17e}\t{}", uv.x, uv.y, u8::from(belongs));
    for vector in [point.curve_3d[0], point.surface[2][2], point.curve_3d[1]] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", vector.x, vector.y, vector.z);
    }
    println!("\t{:.17e}\t{:.17e}", point.curve_uv[1].x, point.curve_uv[1].y);
    Ok(())
}
