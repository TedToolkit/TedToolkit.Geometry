use solidcore::{
    Kernel, Vec3,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{cone::Cone, plane::Plane, surface::Surface},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let base = Extent2d::from_bounds(0., 0., 2., 2.);
    let rect = Extent2d::from_bounds(1., 0.5, 3., 1.5);
    let a = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &base);
    let b = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &rect);
    record(&k, "coincident-rectangles", (&a, &base), (&b, &rect))?;
    record(&k, "coincident-identical", (&a, &base), (&a, &base))?;
    let reversed = Extent2d::from_bounds(0.5, 1., 1.5, 3.);
    let b = plane(Vec3::ZERO, Vec3::Y, Vec3::X, &reversed);
    record(&k, "coincident-reversed", (&a, &base), (&b, &reversed))?;
    let extent = Extent2d::from_bounds(-0.8, -0.65, 0.8, 0.65);
    let w = 0.5_f64.sqrt();
    let b = plane(Vec3::new(1.,0.2,0.), Vec3::new(w,w,0.), Vec3::new(-w,w,0.), &extent);
    record(&k, "coincident-skew", (&a, &base), (&b, &extent))?;
    let adjacent = Extent2d::from_bounds(2., 0.2, 3., 1.8);
    let b = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &adjacent);
    record(&k, "coincident-touch-edge", (&a, &base), (&b, &adjacent))?;
    let apart = Extent2d::from_bounds(2.5, 0.25, 3., 1.8);
    let b = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &apart);
    record(&k, "coincident-separated", (&a, &base), (&b, &apart))?;

    let knots = vec![0., 0., 1., 1.];
    let net = vec![vec![CPoint::new(0.5,0.5,0.,1.), CPoint::new(0.5,1.5,0.,1.)],
        vec![CPoint::new(5.,1.,0.,2.), CPoint::new(5.,3.,0.,2.)]];
    let spline = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 1, 1, knots.clone(), knots)?, false));
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    record(&k, "coincident-rational-plane", (&spline, &unit), (&a, &base))?;

    for (name, lo_a, hi_a, lo_b, hi_b) in [
        ("coincident-cylinder", 0.,105.,30.,125.),
        ("coincident-cylinder-periodic", 0.,360.,0.,360.),
    ] {
        let a = cylinder(&k, 0., lo_a, hi_a)?;
        let b = cylinder(&k, 0.25, lo_b, hi_b)?;
        record(&k, name, (&a, &a.natural_uv_domain_if_built()), (&b, &b.natural_uv_domain_if_built()))?;
    }
    Ok(())
}

pub(super) fn plane(origin: Vec3, x: Vec3, y: Vec3, domain: &Extent2d) -> Surface {
    Surface::from(Plane::new(origin, x, y, Vec2::new(1.,1.), domain))
}

pub(super) fn cylinder(k: &Kernel, z: f64, lo: f64, hi: f64) -> Result<Surface, Box<dyn Error>> {
    let mut c = Cone::new_cylinder_bounded(Vec3::new(0.,0.,z), Vec3::X, Vec3::Y, 1., lo, hi, 1., false, false, false);
    c.make_nurb(k)?;
    Ok(Surface::from(c))
}

pub(super) fn record(k: &Kernel, name: &str, a: (&Surface, &Extent2d), b: (&Surface, &Extent2d)) -> Result<(), Box<dyn Error>> {
    let section = solidcore_ssi::global_surface_intersect(k, a.0, a.1, b.0, b.1, Some(1e-6), Some(0.02))
        .map_err(|error| format!("{name}: {error}"))?.curves;
    print!("{name}\t{}", section.curves_3d.len());
    for (i, curve) in section.curves_3d.iter().enumerate() {
        print!("\t{}", section.curve_types[i] as u32);
        let u = section.surface1_uv_curves[i].as_ref().ok_or("missing first chart curve")?;
        let v = section.surface2_uv_curves[i].as_ref().ok_or("missing second chart curve")?;
        let range = curve.natural_interval();
        for f in [0., 0.18, 0.43, 0.76, 1.] {
            let at = range.min() + f * range.length();
            let p = curve.evaluate_point(k, at)?;
            let s = u.evaluate_point(k, at)?;
            let t = v.evaluate_point(k, at)?;
            for value in [p.x,p.y,p.z,s.x,s.y,t.x,t.y] {
                print!("\t{value:.17e}");
            }
        }
    }
    println!();
    Ok(())
}
