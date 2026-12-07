use solidcore::{
    Kernel, Result,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    math::Vec3,
    surface::{cone::Cone, sphere::{Sphere, SphereOptions}, surface::Surface},
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let full_sphere = Extent2d::from_bounds(0., -70., 360., 70.);
    let mut sphere = Sphere::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y, full_sphere, 2., SphereOptions::default())?;
    sphere.make_nurb(&kernel)?;
    let sphere = Surface::from(sphere);
    sample(&kernel, "sphere-parallel", &sphere, Vec3::new(0.6, 0., 0.8), false)?;
    sample(&kernel, "sphere-eye", &sphere, Vec3::new(1., 1., 6.), true)?;
    let mut band = Sphere::new(&kernel, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(30., -20., 240., 40.), 2., SphereOptions::default())?;
    band.make_nurb(&kernel)?;
    sample(&kernel, "sphere-band", &Surface::from(band), Vec3::new(0.6, 0., 0.8), false)?;

    let cylinder = Surface::from(Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y,
        2., 0., 360., 5., false, false, true));
    sample(&kernel, "cylinder-parallel", &cylinder, Vec3::new(2., 1., 1.), false)?;
    sample(&kernel, "cylinder-eye", &cylinder, Vec3::new(5., 2., 6.), true)?;
    let cone = Surface::from(Cone::new_bounded(Vec3::ZERO, Vec3::X, Vec3::Y,
        2., 4.5, 0., 360., 5., false, false, true));
    sample(&kernel, "cone-parallel", &cone, Vec3::new(2., 1., 1.), false)?;
    sample(&kernel, "cone-eye", &cone, Vec3::new(5., 2., 6.), true)?;
    Ok(())
}

fn sample(kernel: &Kernel, name: &str, surface: &Surface, view: Vec3, eye: bool) -> Result<()> {
    let domain = surface.natural_uv_domain_with_nurb(kernel)?;
    let (curves, uv) = surface.create_silhouette_curves(kernel, &domain, view, eye, Some(1e-6), Some(0.035))
        .inspect_err(|error| eprintln!("{name}: {error}"))?;
    assert_eq!(curves.len(), uv.len(), "{name}");
    print!("{name}\t{}", curves.len());
    for (curve, trim) in curves.iter().zip(&uv) {
        let sp = curve.natural_interval();
        let up = trim.natural_interval();
        for a in [0., 0.25, 0.5, 0.75, 1.] {
            let p = curve.evaluate_point(kernel, sp.min() + a * (sp.max() - sp.min()))?;
            let q = trim.evaluate_point(kernel, up.min() + a * (up.max() - up.min()))?;
            let lifted = surface.evaluate_point(kernel, Vec2::new(q.x, q.y))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                p.x, p.y, p.z, lifted.x, lifted.y, lifted.z);
        }
    }
    println!();
    Ok(())
}
