use std::error::Error;

use solidcore::{
    Kernel, Point3, Vec3,
    blend::fillet_geom::surface_plane_curve::{ends_on_both, surface_plane_curve},
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{cone::Cone, plane::Plane, surface::Surface},
};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let floor = plane(x, y, Vec2::new(100., 1.), Extent2d::from_bounds(-1., -50., 1., 50.));
    let along = Vec3::new(1., -0.01, 0.).unitize()?;
    let across = along.cross(Vec3::new(0.01, 1., 1.).unitize()?);
    let cutter = plane(along, across, Vec2::new(1., 1.), Extent2d::from_bounds(-1., -1., 1., 1.));
    emit(&k, "uneven", &floor, &cutter, Point3::new(10., -0.100002, 2e-6),
        Point3::new(20., -0.2, 0.), None, 4e-5)?;
    emit(&k, "off-plane", &floor, &cutter, Point3::new(10., -0.15, 0.),
        Point3::new(20., -0.2, 0.), None, 4e-5)?;
    emit(&k, "wrong-direction", &floor, &cutter, Point3::new(10., -0.1, 0.),
        Point3::new(20., -0.2, 0.), Some(-along), 4e-5)?;
    let small = plane(x, y, Vec2::new(1., 1.), Extent2d::from_bounds(-1., -1., 1., 1.));
    let wall = plane(y, z, Vec2::new(1., 1.), Extent2d::from_bounds(-50., -50., 50., 50.));
    let ends = [Point3::new(0., 0.5, 0.), Point3::new(0., 3., 0.)];
    let on = ends_on_both(&k, [&small, &wall], ends, 4e-5)?;
    let off = ends_on_both(&k, [&small, &wall], [ends[0], Point3::new(0., 3., 0.001)], 4e-5)?;
    println!("ends-on-both\t{}\t{}", u8::from(on), u8::from(off));

    let net = [[0., 0.], [0.5, 0.], [1., 1.]].into_iter()
        .map(|[u, v]| vec![CPoint::new(u, v, -1., 1.), CPoint::new(u, v, 1., 1.)]).collect();
    let spline = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        net, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, false));
    let horizontal = plane(x, y, Vec2::new(1., 1.), Extent2d::from_bounds(-2., -2., 2., 2.));
    let a = Point3::new(0.13, 0.13 * 0.13, 0.);
    let b = Point3::new(0.87, 0.87 * 0.87, 0.);
    emit(&k, "parabola", &spline, &horizontal, a, b, None, 1e-6)?;
    emit(&k, "reversed-parabola", &spline, &horizontal, b, a, None, 1e-6)?;
    emit(&k, "coincident", &floor, &horizontal, a, b, None, 1e-6)?;

    let cylinder = Surface::from(Cone::new_cylinder_bounded(
        Point3::new(0., 0., -1.), x, y, 2., 0., 360., 2., false, false, true,
    ));
    let point = |angle: f64| Point3::new(2. * angle.cos(), 2. * angle.sin(), 0.);
    let direction = Vec3::new(-6.1f64.sin(), 6.1f64.cos(), 0.);
    emit(&k, "cylinder-seam", &cylinder, &horizontal, point(6.1), point(0.3), Some(direction), 1e-6)?;
    emit(&k, "cylinder-long", &cylinder, &horizontal, point(6.1), point(0.3), Some(-direction), 1e-6)
}

fn plane(u: Vec3, v: Vec3, scale: Vec2, domain: Extent2d) -> Surface {
    Surface::from(Plane::new(Point3::ZERO, u, v, scale, &domain))
}

fn emit(k: &Kernel, name: &str, surface: &Surface, plane: &Surface, start: Point3, end: Point3,
    direction: Option<Vec3>, tolerance: f64) -> Result<(), Box<dyn Error>> {
    print!("{name}");
    match surface_plane_curve(k, surface, plane, start, end, direction, tolerance, 0.1) {
        Ok(section) => {
            print!("\t1");
            let interval = section.curve_3d.natural_interval();
            for f in [0., 0.25, 0.5, 0.75, 1.] {
                let t = interval.min() + f * (interval.max() - interval.min());
                let p = section.curve_3d.evaluate_point(k, t)?;
                let uv = section.uv_surface.evaluate_point(k, t)?;
                let st = section.uv_plane.evaluate_point(k, t)?;
                for item in [p.x, p.y, p.z, uv.x, uv.y, st.x, st.y] { print!("\t{item:.17e}"); }
            }
        }
        Err(error) if matches!(name, "off-plane" | "wrong-direction" | "coincident" | "cylinder-seam" | "cylinder-long")
            && error.blend_failure().is_some() => {
            eprintln!("{name}: {error}");
            print!("\t0");
        }
        Err(error) => return Err(error.into()),
    }
    println!();
    Ok(())
}
