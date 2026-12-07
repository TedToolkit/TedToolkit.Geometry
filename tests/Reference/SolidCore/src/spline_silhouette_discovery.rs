use solidcore::{
    Kernel, Result,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    math::Vec3,
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net},
    surface::surface::Surface,
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let domain = Extent2d::from_bounds(0., 0., 1., 1.);
    let x = [0., 0.0625, -1. / 24., 1. / 48.];
    let rows = x.iter().enumerate().map(|(i, &x)|
        [0., 1.].into_iter().map(|y| CPoint::new(x, y, i as f64 / 3., NOW)).collect()).collect();
    let folded = Surface::from(BSplineSurface::from_nurb(
        Net::new(rows, 3, 1, vec![0., 0., 0., 0., 1., 1., 1., 1.], vec![0., 0., 1., 1.])?, false));
    sample(&kernel, "two-rulings", &folded, &domain, Vec3::Z, false)?;
    let mut bowl = Vec::new();
    for i in 0..=2 {
        bowl.push((0..=2).map(|j| CPoint::new(i as f64 / 2., j as f64 / 2.,
            f64::from((i == 2) as u8 + (j == 2) as u8), NOW)).collect());
    }
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let bowl = Surface::from(BSplineSurface::from_nurb(Net::new(bowl, 2, 2, knots.clone(), knots)?, false));
    sample(&kernel, "off-centre", &bowl, &domain, Vec3::new(0.27, 0.61, 0.27_f64.powi(2) + 0.61_f64.powi(2) - 0.08_f64.powi(2)), true)?;
    sample(&kernel, "restricted", &bowl, &Extent2d::from_bounds(0.2, 0.25, 0.8, 0.65),
        Vec3::new(1., 2., 3.), false)?;
    Ok(())
}

fn sample(k: &Kernel, name: &str, surface: &Surface, domain: &Extent2d, view: Vec3, perspective: bool) -> Result<()> {
    let (curves, trims) = surface.create_silhouette_curves(k, domain, view, perspective, Some(1e-6), Some(0.1))
        .inspect_err(|e| eprintln!("{name}: {e}"))?;
    assert_eq!(curves.len(), trims.len());
    println!("{name}-count\t{}", curves.len());
    for (i, (curve, trim)) in curves.iter().zip(&trims).enumerate() {
        let interval = trim.natural_interval();
        print!("{name}-{i}");
        for j in 0..=8 {
            let t = interval.min() + (interval.max() - interval.min()) * f64::from(j) / 8.;
            let p = curve.evaluate_point(k, t)?;
            let uv = trim.evaluate_point(k, t)?;
            let lift = surface.evaluate_point(k, Vec2::new(uv.x, uv.y))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                uv.x, uv.y, p.x, p.y, p.z, lift.x, lift.y, lift.z);
        }
        println!();
    }
    Ok(())
}
