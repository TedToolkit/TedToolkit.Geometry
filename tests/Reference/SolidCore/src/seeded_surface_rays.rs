use solidcore::{
    Kernel, Result,
    geom::{extent3d::Extent3d, grid::Grid},
    intersect::ray_tracer::{RayObject, RayTracer},
    math::{BIG_DOUBLE, Vec3},
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic},
    surface::surface::Surface,
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let scene = Extent3d::from_bounds(-2., -1., -1., 3., 2., 4.);
    let plane = bilinear([Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::new(1., 1., 0.)])?;
    let rotated = bilinear([Vec3::ZERO, Vec3::new(1., 1., 0.), Vec3::new(0., 0.1, 0.),
        Vec3::new(1., 1.1, 0.)])?;
    let controls = [0.25, -0.25, 0.25].into_iter().enumerate().map(|(i, z)| {
        [0., 1.].into_iter().map(|y| CPoint::new(i as f64 / 2., y, z, NOW)).collect()
    }).collect();
    let valley = Surface::from(BSplineSurface::from_nurb(
        srf_basic::Surface::new(controls, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, false));
    for (surface, rays) in [
        (&plane, &[
            ("head-on", Vec3::new(0.32, 0.7, 2.), -Vec3::Z, BIG_DOUBLE),
            ("from-below", Vec3::new(0.32, 0.7, -0.4), Vec3::Z, BIG_DOUBLE),
            ("short", Vec3::new(0.32, 0.7, 2.), -Vec3::Z, 1.99),
            ("coplanar", Vec3::new(0.25, 0.35, 0.), Vec3::X, BIG_DOUBLE),
        ][..]),
        (&rotated, &[
            ("outside-oriented-box", Vec3::new(0.1, 0.9, 2.), -Vec3::Z, BIG_DOUBLE),
            ("inside-oriented-box", Vec3::new(0.42, 0.47, 2.), -Vec3::Z, BIG_DOUBLE),
        ][..]),
        (&valley, &[
            ("nearest-shallow", Vec3::new(-1., 0.35, 0.01), Vec3::X, BIG_DOUBLE),
            ("reverse-shallow", Vec3::new(2., 0.35, 0.01), -Vec3::X, BIG_DOUBLE),
            ("after-first-root", Vec3::new(0.46, 0.35, 0.01), Vec3::X, BIG_DOUBLE),
            ("limit-between-roots", Vec3::new(-1., 0.35, 0.01), Vec3::X, 1.5),
            ("closely-spaced", Vec3::new(-1., 0.35, 1e-6), Vec3::X, BIG_DOUBLE),
            ("shallow-miss", Vec3::new(-1., 0.35, -2e-5), Vec3::X, BIG_DOUBLE),
        ][..]),
    ] {
        let mut tracer = RayTracer::new(Grid::new(&scene, [3, 4, 5])?, 1e-6, 1e-12);
        tracer.set_solver_tolerance(1e-7);
        tracer.add_surface_to_grid(&kernel, surface)?;
        for &(name, origin, direction, limit) in rays {
            let witness = tracer.fire_ray(&kernel, origin, direction, limit)?;
            print!("{name}\t{}", u8::from(witness.hits_something));
            if witness.hits_something {
                assert_eq!(witness.solution.objects[0], Some(RayObject::Surface(0)));
                for value in &witness.solution.start.parameters[..9] {
                    print!("\t{value:.17e}");
                }
            }
            println!();
        }
    }
    Ok(())
}

fn bilinear([a, b, c, d]: [Vec3; 4]) -> Result<Surface> {
    Ok(Surface::from(BSplineSurface::create_bilinear_surface(a, b, c, d)?))
}
