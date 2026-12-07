use solidcore::{
    Kernel,
    blend::fillet_exact::{BlendSpine, ClassInputs, classify_supports},
    geom::{axis2_placement::Axis2Placement, vector2d::Point2},
    math::{Point3, Vec3},
    nurbs::{b_spline_curve::NurbCircleParam, b_spline_surface::BSplineSurface},
    surface::{cone::p1::Cone, plane::p1::Plane, surface::Surface},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let first = plane(Point3::new(0., 30., 0.), y);
    let second = plane(Point3::new(0., 0., 20.), z);
    observe(&k, "planes", [&first, &second], [-4., -4.],
        Point3::new(0., 26., 16.), Point3::new(40., 26., 16.))?;
    let o = Point3::new(10., 30., -7.);
    let first = plane(o, y);
    let second = plane(o, Vec3::new(0., 0.6, 0.8));
    observe(&k, "skew-planes", [&first, &second], [2., -2.],
        Point3::new(20., 32., -11.), Point3::new(0., 32., -11.))?;

    let first = plane(Point3::ZERO, y);
    let second = cylinder(Point3::ZERO, false);
    for (key, x) in [("plane-cylinder-positive", 3.), ("plane-cylinder-negative", -3.)] {
        observe(&k, key, [&first, &second], [1., -1.], Point3::new(x, 1., 1.), Point3::new(x, 1., 8.))?;
    }
    let first = cylinder(Point3::ZERO, false);
    let second = cylinder(Point3::new(4., 0., 10.), true);
    for (key, y) in [("cylinders-positive", 2.), ("cylinders-negative", -2.)] {
        observe(&k, key, [&first, &second], [-1., -1.], Point3::new(2., y, 0.), Point3::new(2., y, 6.))?;
    }
    Ok(())
}

fn plane(origin: Point3, normal: Vec3) -> Surface {
    Surface::from(Plane::from_normal(origin, normal))
}

fn cylinder(origin: Point3, reversed: bool) -> Surface {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., if reversed { -1. } else { 1. }, 0.);
    Surface::from(Cone::new_cylinder_bounded(origin, x, y, 4., 0., 360., 20., false, false, true))
}

fn observe(k: &Kernel, key: &str, supports: [&Surface; 2], offsets: [f64; 2], start: Point3, end: Point3)
    -> Result<(), Box<dyn Error>>
{
    let inputs = ClassInputs { uv: [Point2::new(0.5, 0.5); 2], offsets, centre: start + (end - start) * 0.5,
        tol: 1e-8, ball_on_collapsed: false, radii_can_change: false };
    let blend = classify_supports(k, supports, &inputs)?;
    if blend.spine != BlendSpine::Line {
        return Err(format!("{key}: expected a straight spine, got {:?}", blend.spine).into());
    }
    let project = |p: Point3| blend.point + blend.dir * (p - blend.point).dot(blend.dir);
    let a = project(start);
    let b = project(end);
    let direction = (b - a).unitize()?;
    let length = a.distance(b);
    let first = [blend.faces[0].foot(a).ok_or("Missing first foot")?, blend.faces[0].foot(b).ok_or("Missing first foot")?];
    let second = [blend.faces[1].foot(a).ok_or("Missing second foot")?, blend.faces[1].foot(b).ok_or("Missing second foot")?];
    let p = (first[0] - a).unitize()?;
    let q = (second[0] - a).unitize()?;
    let angle = direction.dot(p.cross(q)).atan2(p.dot(q));
    let reverse = angle < 0.;
    let x = if reverse { q } else { p };
    let frame = Axis2Placement::new(a, x, direction.cross(x));
    let surface = Surface::from(BSplineSurface::create_cone_patch(
        &frame, blend.radius, blend.radius, 0., angle.abs().to_degrees(), length, NurbCircleParam::Quadratic,
    )?);
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    print!("{key}\t{length:.17e}\t{:.17e}\t{:.17e}", angle.abs(), blend.radius);
    for point in [a, b, first[0], first[1], second[0], second[1]] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
    }
    for (s, t) in [(0., 0.), (0.21, 0.30), (0.48, 0.65), (0.97, 0.77), (1., 1.)] {
        let uv = domain.evaluate(if reverse { 1. - t } else { t }, s);
        let p = surface.evaluate_point(k, uv)?;
        print!("\t{s:.17e}\t{t:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    println!();
    Ok(())
}
