use std::error::Error;
use std::f64::consts::PI;

#[path = "short_fillet_section.rs"]
mod short_fillet_section;

use solidcore::{
    Kernel, Point3, Vec3,
    blend::fillet_geom::p2::{SrfSrfOptions, srf_srf_intersection},
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{cone::Cone, plane::Plane, surface::Surface},
};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let bounds = Extent2d::from_bounds(-3., -3., 3., 3.);
    let plane = Surface::from(Plane::new(Point3::ZERO, x, y, Vec2::new(1., 1.), &bounds));
    let circuit = Surface::from(Cone::new_cylinder_bounded(
        Point3::new(0.5, 0.5, -1.), x, y, 0.25, 0., 360., 2., false, false, true,
    ));
    let point = |angle: f64| Point3::new(0.5 + 0.25 * angle.cos(), 0.5 + 0.25 * angle.sin(), 0.);
    let t = 0.2 * PI;
    let along = Vec3::new(-t.sin(), t.cos(), 0.);
    let ends = [Some(point(t)), Some(point(0.7 * PI))];
    emit(&k, "circle-positive", [&circuit, &plane], ends, Some(along), None)?;
    emit(&k, "circle-negative", [&circuit, &plane], ends, Some(-along), None)?;
    emit(&k, "circle-refusal", [&circuit, &plane], ends, Some(Vec3::new(0., 0., 1.)), None)?;

    // z=(u-.25)(u-.75) with the positive-length direction scaled by 1+u.
    let control = [0.1875, -0.3125, 0.1875];
    let net = control.iter().enumerate().map(|(i, &z)| {
        let u = i as f64 / 2.;
        vec![CPoint::new(u, 0., z, 1.), CPoint::new(u, 1. + u, z, 1.)]
    }).collect();
    let branches = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        net, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, false));
    emit(&k, "longest", [&branches, &plane], [None, None], None, None)?;
    emit(&k, "reference", [&branches, &plane], [None, None], None, Some(Point3::new(0.2, 0.55, 0.01)))?;
    emit(&k, "reverse", [&branches, &plane],
        [Some(Point3::new(0.25, 1., 0.)), Some(Point3::new(0.25, 0.2, 0.))], None, None)?;
    short_fillet_section::run(&k)
}

fn emit(k: &Kernel, name: &str, [first, second]: [&Surface; 2], [start, end]: [Option<Point3>; 2],
    mut direction: Option<Vec3>, reference: Option<Point3>) -> Result<(), Box<dyn Error>> {
    let options = SrfSrfOptions { closed_by_start_direction: direction.is_some(), ref_point: reference, ..Default::default() };
    match srf_srf_intersection(k, start, end, direction.as_mut(), None, first, second, 1e-6, 0.1, options) {
        Ok(answer) => {
            let curve = answer.curve_3d.ok_or("missing selected curve")?;
            let range = curve.natural_interval();
            let length = curve.approximate_length(k, &range, 5, false)?.0;
            print!("{name}\t1\t{length:.17e}");
            for f in [0., 0.25, 0.5, 0.75, 1.] {
                let t = range.min() + (range.max() - range.min()) * f;
                let p = curve.evaluate_point(k, t)?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
            }
        }
        Err(error) if name == "circle-refusal" && error.blend_failure().is_some() => print!("{name}\t0"),
        Err(error) => return Err(format!("{name}: {error:?}").into()),
    }
    println!();
    Ok(())
}
