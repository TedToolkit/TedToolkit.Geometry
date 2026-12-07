use solidcore::{
    Kernel, Vec3,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{plane::Plane, surface::Surface},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let patch_domain = Extent2d::from_points(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let plane_domain = Extent2d::from_points(Vec2::new(-2.0, -2.0), Vec2::new(2.0, 2.0));
    let plane = Surface::from(Plane::new(Vec3::new(0.0, 0.0, 0.2), Vec3::X, Vec3::Y, Vec2::new(1.0, 1.0), &plane_domain));
    for name in ["parabolic", "rational"] {
        let corners = if name == "parabolic" {
            [(0.0, 0.0, 1.0), (0.5, 0.0, 1.0), (1.0, 1.0, 1.0)]
        } else {
            [(1.0, 0.0, 1.0), (1.0, 1.0, 0.5_f64.sqrt()), (0.0, 1.0, 1.0)]
        };
        let net = corners.into_iter().map(|(x, y, w)|
            vec![CPoint::new(x * w, y * w, 0.0, w), CPoint::new(x * w, y * w, w, w)]).collect();
        let patch = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 2, 1,
            vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, false));
        let section = solidcore_ssi::global_surface_intersect(&k, &patch, &patch_domain, &plane, &plane_domain,
            Some(1e-6), Some(0.02))?.curves;
        let [curve] = section.curves_3d.as_slice() else { return Err(format!("expected one {name} crossing").into()) };
        let first = section.surface1_uv_curves[0].as_ref().ok_or("missing first UV trace")?;
        let second = section.surface2_uv_curves[0].as_ref().ok_or("missing second UV trace")?;
        let range = curve.natural_interval();
        print!("{name}\t{}\t{:.17e}\t{:.17e}", section.curve_types[0] as u32, section.deviations[0], range.length());
        for fraction in [0., 0.14, 0.37, 0.61, 0.83, 1.] {
            let t = range.min() + fraction * range.length();
            let point = curve.evaluate_point(&k, t)?;
            let uv = first.evaluate_point(&k, t)?;
            let st = second.evaluate_point(&k, t)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                point.x, point.y, point.z, uv.x, uv.y, st.x, st.y);
        }
        println!();
    }
    Ok(())
}
