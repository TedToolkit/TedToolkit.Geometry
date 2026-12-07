use solidcore::geom::{extent2d::Extent2d, vector2d::Vec2};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::{
    b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net,
};
use solidcore::query::normal::{certify, surface_normal, surface_point, Sense};
use solidcore::surface::{plane::Plane, surface::Surface};
use solidcore::Result;

fn main() -> Result<()> {
    let k = Kernel::default();
    let domain = Extent2d::from_bounds(-1., -1., 1., 1.);
    let plane = Surface::from(Plane::new(Vec3::new(3., 5., -7.), Vec3::X, Vec3::new(0., 0.6, 0.8),
        Vec2::new(2., 4.), &domain));
    observe(&k, "affine", &plane, Vec2::new(0.24, -0.31));
    observe(&k, "plane-clamped", &plane, Vec2::new(2., -3.));
    let n = surface_normal(&k, &plane, Vec2::ZERO)?.value;
    for (name, value, sense) in [
        ("moved-normal", n + Vec3::X * 0.001, Sense::Surface),
        ("wrong-sense", -n, Sense::Surface),
        ("reversed-sense", -n, Sense::Reversed),
        ("zero-normal", Vec3::ZERO, Sense::Surface),
    ] {
        match certify(&k, &plane, Vec2::ZERO, value, sense) {
            Ok(n) => println!("{name}\t1\t{:.17e}", n.bound),
            Err(_) => println!("{name}\t0\t0"),
        }
    }

    let u = vec![0., 0., 0.5, 1., 1.];
    let v = vec![0., 0., 1., 1.];
    let fold = [[0., 0.], [1., 0.], [2., 1.]].into_iter()
        .map(|[x, z]| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 1., z, NOW)])
        .collect();
    let fold = Surface::from(BSplineSurface::from_nurb(Net::new(fold, 1, 1, u, v.clone())?, false));
    observe(&k, "left-on-knot", &fold, Vec2::new(0.5, 0.25));
    observe(&k, "after-knot", &fold, Vec2::new(0.75, 0.25));
    observe(&k, "end-knot", &fold, Vec2::new(1., 1.));
    observe(&k, "outside", &fold, Vec2::new(-0.2, 0.));
    observe(&k, "invalid-uv", &fold, Vec2::new(f64::NAN, 0.));

    let rational = vec![
        vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0., 1., 1., 1.)],
        vec![CPoint::new(2., 0., 2., 2.), CPoint::new(1., 1., 1.5, 1.)],
        vec![CPoint::new(8., 0., 0., 4.), CPoint::new(4., 2., 1., 2.)],
    ];
    let rational = Surface::from(BSplineSurface::from_nurb(Net::new(
        rational, 2, 1, vec![-1., -1., -1., 2., 2., 2.], v.clone())?, false));
    observe(&k, "rational", &rational, Vec2::new(0.17, 0.63));
    let collapsed = vec![
        vec![CPoint::new(0., 0., 0., NOW); 2],
        vec![CPoint::new(1., 0., 0., NOW), CPoint::new(1., 1., 0., NOW)],
    ];
    let collapsed = Surface::from(BSplineSurface::from_nurb(Net::new(collapsed, 1, 1, v.clone(), v)?, false));
    observe(&k, "collapsed", &collapsed, Vec2::new(0., 0.5));
    Ok(())
}

fn observe(k: &Kernel, name: &str, surface: &Surface, uv: Vec2) {
    print!("{name}");
    match surface_point(k, surface, uv) {
        Ok(bounds) => {
            print!("\t1");
            for c in bounds {
                print!("\t{:.17e}\t{:.17e}", c.lo, c.hi);
            }
        }
        Err(_) => print!("\t0\t0\t0\t0\t0\t0\t0"),
    }
    match surface_normal(k, surface, uv) {
        Ok(n) => println!("\t1\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", n.value.x, n.value.y, n.value.z, n.bound),
        Err(_) => println!("\t0\t0\t0\t0\t0"),
    }
}
