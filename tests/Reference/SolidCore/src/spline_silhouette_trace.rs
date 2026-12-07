use solidcore::{
    Kernel, Result,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    math::Vec3,
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net},
    surface::surface::Surface,
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let uv = Extent2d::from_bounds(0., 0., 1., 1.);
    let mut bowl = Vec::new();
    for i in 0..=2 {
        bowl.push((0..=2).map(|j| CPoint::new(i as f64 / 2., j as f64 / 2.,
            f64::from((i == 2) as u8 + (j == 2) as u8), NOW)).collect());
    }
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let bowl = Surface::from(BSplineSurface::from_nurb(Net::new(bowl, 2, 2, knots.clone(), knots)?, false));
    sample(&kernel, "bowl-open", &bowl, &uv, Vec3::new(1., 2., 3.), false)?;
    sample(&kernel, "bowl-closed", &bowl, &uv, Vec3::new(0.5, 0.5, 0.41), true)?;
    Ok(())
}

fn sample(kernel: &Kernel, name: &str, surface: &Surface, domain: &Extent2d, view: Vec3, perspective: bool) -> Result<()> {
    let (curves, trims) = surface.create_silhouette_curves(kernel, domain, view, perspective, Some(1e-6), Some(0.1))
        .inspect_err(|error| eprintln!("{name}: {error}"))?;
    assert_eq!(curves.len(), trims.len());
    assert!(!curves.is_empty(), "{name}");
    print!("{name}\t{}", curves.len());
    for (curve, trim) in curves.iter().zip(&trims) {
        let range = trim.natural_interval();
        assert_eq!(curve.natural_interval(), range);
        for i in 0..=8 {
            let t = range.min() + (range.max() - range.min()) * f64::from(i) / 8.;
            let uv = trim.evaluate_point(kernel, t)?;
            let xyz = curve.evaluate_point(kernel, t)?;
            let lifted = surface.evaluate_point(kernel, Vec2::new(uv.x, uv.y))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                uv.x, uv.y, xyz.x, xyz.y, xyz.z, lifted.x, lifted.y, lifted.z);
        }
    }
    println!();
    Ok(())
}
