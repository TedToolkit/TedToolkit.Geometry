// Compares the cutting planes of piece.rs against SolidCore's analytic intersections.
use solidcore::{
    Kernel,
    geom::{axis2_placement::Axis2Placement, global_solver::SolverOperation},
    math::{BIG_DOUBLE, Point3, Vec3},
    surface::{cone::Cone, plane::Plane, sphere::Sphere, surface::Surface},
};
use std::error::Error;

pub(super) fn emit() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let axis = Axis2Placement::new(Point3::ZERO, Vec3::X, Vec3::Y);
    let tilt = Vec3::new(0.3, -0.2, 1.);
    for (name, radius, slope, height) in [("cylinder", 10., 0., 20.), ("cone", 4., 0.4, 20.)] {
        let surface = Surface::from(Cone::create_canonical(&k, &axis, radius, radius + slope * height, height, false, false)?);
        let start = Point3::new(radius + slope * 6., 0., 6.);
        observe(&k, name, &surface, start, tilt, |angle| {
            let (sin, cos) = angle.sin_cos();
            let factor = tilt.x * cos + tilt.y * sin;
            let axial = (tilt.dot(start) - radius * factor) / (1. + slope * factor);
            let r = radius + slope * axial;
            Point3::new(r * cos, r * sin, axial)
        })?;
    }
    let sphere = Surface::from(Sphere::create_canonical(&k, &axis, 8.)?);
    let r = (64.0f64 - 3.5 * 3.5).sqrt();
    observe(&k, "sphere", &sphere, Point3::new(r, 0., 3.5), Vec3::Z, |angle| {
        let (sin, cos) = angle.sin_cos();
        Point3::new(r * cos, r * sin, 3.5)
    })
}

fn observe(k: &Kernel, name: &str, support: &Surface, start: Point3, normal: Vec3, site: impl Fn(f64) -> Point3)
    -> Result<(), Box<dyn Error>>
{
    let plane = Surface::from(Plane::from_normal(start, normal));
    let first = support.natural_uv_domain_with_nurb(k)?;
    let second = plane.natural_uv_domain_with_nurb(k)?;
    let intersections = support.global_surface_intersect(k, &first, &plane, &second, [true, true], Some(1e-7), None)?;
    print!("setback-section-{name}\t{:.17e}\t{:.17e}\t{:.17e}", normal.x, normal.y, normal.z);
    for i in 0..=16 {
        let target = site(0.4 * f64::from(i) / 16.);
        let mut closest = None;
        for curve in &intersections.curves_3d {
            let domain = curve.natural_interval();
            let hit = curve.drop_point(k, &domain, target, None, BIG_DOUBLE, None, SolverOperation::Minimize)?;
            if hit.success && closest.is_none_or(|(distance, _)| hit.distance < distance) {
                closest = Some((hit.distance, curve.evaluate_point(k, hit.parameter)?));
            }
        }
        let (distance, point) = closest.ok_or("native setback plane has no intersection curve")?;
        if distance > 1e-8 {
            return Err(format!("{name}: analytic witness is {distance} from the native curve").into());
        }
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
    }
    println!();
    Ok(())
}
