use solidcore::curve::{curve::Curve, line::Line};
use solidcore::geom::{extent2d::Extent2d, vector2d::Vec2};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NetCurve, math::{CPoint, NOW}};
use solidcore::query::normal::{surface_normal, surface_point};
use solidcore::surface::{surf_of_extrusion::SurfOfExtrusion, surface::Surface};
use solidcore::Result;

fn main() -> Result<()> {
    let k = Kernel::default();
    let line = Curve::from(Line::from_points(Vec3::ZERO, Vec3::new(1., 0., 1.), 3));
    let line = build(&k, line, Vec3::Y)?;
    print_net("line-net", &line)?;
    let line = Surface::from(line);
    observe(&k, "line", &line, Vec2::new(0.537, -0.8125))?;
    observe(&k, "line-end", &line, Vec2::new(1., 4.))?;

    let rational = Curve::from(BSplineCurve::from_nurb(NetCurve::new(vec![
        CPoint::new(0., 0., 0., 1.), CPoint::new(2., 0., 2., 2.), CPoint::new(12., 0., 8., 4.)
    ], 2, vec![0., 0., 0., 1., 1., 1.])?, 3, true));
    let rational = build(&k, rational, Vec3::Y * 2.)?;
    print_net("rational-net", &rational)?;
    observe(&k, "rational", &Surface::from(rational), Vec2::new(0.37, -0.7))?;

    let fold = Curve::from(BSplineCurve::from_nurb(NetCurve::new(vec![
        CPoint::new(0., 0., 0., NOW), CPoint::new(1., 0., 0., NOW), CPoint::new(2., 0., 1., NOW)
    ], 1, vec![0., 0., 0.5, 1., 1.])?, 3, false));
    let fold = Surface::from(build(&k, fold, Vec3::Y)?);
    observe(&k, "left-knot", &fold, Vec2::new(0.5, 0.75))?;
    observe(&k, "after-knot", &fold, Vec2::new(0.75, 0.75))?;
    Ok(())
}

fn build(k: &Kernel, profile: Curve, axis: Vec3) -> Result<SurfOfExtrusion> {
    let domain = Extent2d::from_bounds(0., -2., 1., 4.);
    let mut extrusion = SurfOfExtrusion::new(k, profile, Vec3::ZERO, axis, domain, false)?;
    extrusion.make_nurb(k)?;
    Ok(extrusion)
}

fn observe(k: &Kernel, name: &str, surface: &Surface, uv: Vec2) -> Result<()> {
    let point = surface_point(k, surface, uv)?;
    let normal = surface_normal(k, surface, uv)?;
    print!("{name}");
    for value in point {
        print!("\t{:.17e}\t{:.17e}", value.lo, value.hi);
    }
    println!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        normal.value.x, normal.value.y, normal.value.z, normal.bound);
    Ok(())
}

fn print_net(name: &str, surface: &SurfOfExtrusion) -> Result<()> {
    let net = surface.base().gw_nurb().unwrap();
    print!("{name}");
    for row in 0..=net.n() {
        for col in 0..=net.m() {
            let c = net.cpt(row, col)?;
            let weight = if c.w == NOW { 1. } else { c.w };
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", c.x / weight, c.y / weight, c.z / weight, weight);
        }
    }
    println!();
    Ok(())
}
