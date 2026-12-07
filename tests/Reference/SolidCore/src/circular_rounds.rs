use solidcore::{
    Kernel,
    blend::fillet_exact::{BlendSpine, ClassInputs, circle_spine_station, classify_supports},
    eval::{Frame, Surface as EvalSurface, SurfaceEval},
    geom::{extent2d::Extent2d, vector2d::Point2},
    math::{Point3, Vec3},
    surface::{cone::p1::Cone, plane::p1::Plane, sphere::{Sphere, SphereOptions},
        surface::Surface, torus::{Torus, TorusOptions}},
};
use std::{error::Error, f64::consts::TAU};

const X: Vec3 = Vec3::new(1., 0., 0.);
const Y: Vec3 = Vec3::new(0., 1., 0.);
const Z: Vec3 = Vec3::new(0., 0., 1.);

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let base = plane(0., -Z);
    let large = cylinder(10.);
    observe(&k, "rim", [&base, &large], -2.5, Point3::new(8., 0., 2.5), TAU)?;
    let small = cylinder(1.5);
    observe(&k, "local-spindle", [&base, &small], -1., Point3::new(0.5, 0., 1.), 2.1)?;

    let cone = Surface::from(Cone::new_bounded(Point3::ZERO, X, Y, 3., 8., 0., 360., 10., false, false, true));
    let top = plane(6., Z);
    observe(&k, "cone-plane", [&cone, &top], -1., Point3::new(3., 4., 5.), 3.2)?;

    let lower = sphere(&k, 0.)?;
    let upper = sphere(&k, 4.)?;
    observe(&k, "sphere-plane-reversed", [&lower, &base], -1., Point3::new(4., 0., 1.), -1.7)?;
    observe(&k, "sphere-sphere", [&lower, &upper], -1., Point3::new(3., 0., 3.), 2.2)?;
    let cylinder = cylinder(3.);
    for (key, z) in [("sphere-cylinder-upper", 4.), ("sphere-cylinder-lower", -4.)] {
        observe(&k, key, [&lower, &cylinder], 0.5, Point3::new(3., 0., z), 2.5)?;
    }

    let plane = plane(0., Z);
    let torus = torus(&k, 0.)?;
    for (key, r) in [("torus-plane-inner", 4.), ("torus-plane-outer", 10.)] {
        observe(&k, key, [&torus, &plane], 1., Point3::new(r, 0., 1.), 2.8)?;
    }
    let broad = Surface::from(Torus::new(&k, Point3::ZERO, X, Y,
        Extent2d::from_bounds(0., 0., 360., 360.), 30., 8., TorusOptions::default())?);
    for (key, r) in [("torus-plane-inward-inner", 22.), ("torus-plane-inward-outer", 38.)] {
        observe(&k, key, [&broad, &base], -0.8, Point3::new(r, 0., 0.8), 1.6)?;
    }
    let other = Surface::from(Torus::new(&k, Point3::new(0., 0., 2.), X, Y,
        Extent2d::from_bounds(0., 0., 360., 360.), 7., 2., TorusOptions::default())?);
    observe(&k, "torus-torus", [&torus, &other], 1., Point3::new(10., 0., 1.), 4.1)?;
    Ok(())
}

fn plane(z: f64, normal: Vec3) -> Surface {
    Surface::from(Plane::from_normal(Point3::new(0., 0., z), normal))
}

fn cylinder(radius: f64) -> Surface {
    Surface::from(Cone::new_cylinder_bounded(Point3::new(0., 0., -12.), X, Y,
        radius, 0., 360., 24., false, false, true))
}

fn sphere(k: &Kernel, z: f64) -> Result<Surface, Box<dyn Error>> {
    Ok(Surface::from(Sphere::new(k, Point3::new(0., 0., z), X, Y,
        Extent2d::from_bounds(0., -90., 360., 90.), 5., SphereOptions::default())?))
}

fn torus(k: &Kernel, z: f64) -> Result<Surface, Box<dyn Error>> {
    Ok(Surface::from(Torus::new(k, Point3::new(0., 0., z), X, Y,
        Extent2d::from_bounds(0., 0., 360., 360.), 7., 2., TorusOptions::default())?))
}

fn observe(k: &Kernel, key: &str, supports: [&Surface; 2], offset: f64, hint: Point3, sweep: f64)
    -> Result<(), Box<dyn Error>>
{
    let inputs = ClassInputs { uv: [Point2::new(0.3, 0.4); 2], offsets: [offset; 2], centre: hint,
        tol: 1e-8, ball_on_collapsed: false, radii_can_change: false };
    let blend = classify_supports(k, supports, &inputs)?;
    if blend.spine != BlendSpine::Circle {
        return Err(format!("{key}: expected a circular spine, got {:?}", blend.spine).into());
    }
    let center = circle_spine_station(&blend, hint).ok_or("Missing circular station")?;
    let origin = blend.point + blend.dir * (center - blend.point).dot(blend.dir);
    let r = origin.distance(center);
    let x = (center - origin).unitize()?;
    // The cases use +Z for a cylindrical, conical or toroidal support and the plane
    // normal for sphere/plane. Match the managed API's explicit choice of sweep direction.
    let axis = if key == "sphere-plane-reversed" { -Z } else { Z };
    let z = axis * sweep.signum();
    let y = z.cross(x);
    let feet = [blend.faces[0].foot(center).ok_or("Missing first foot")?, blend.faces[1].foot(center).ok_or("Missing second foot")?];
    let phase = |p: Point3| (p - center).dot(z).atan2((p - center).dot(x));
    let start = phase(feet[0]);
    let difference = phase(feet[1]) - start;
    let section = difference.sin().atan2(difference.cos());
    let surface = SurfaceEval::new(&EvalSurface::Torus {
        frame: Frame { origin: [origin.x, origin.y, origin.z], x_axis: [x.x, x.y, x.z], y_axis: [y.x, y.y, y.z] },
        major_radius: r, minor_radius: blend.radius, tube_start: start,
    })?;
    print!("{key}\t{r:.17e}\t{:.17e}\t{:.17e}", blend.radius, section.abs());
    for p in [center, feet[0], feet[1]] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    for (u, v) in [(0., 0.), (0.17, 0.36), (0.63, 0.68), (0.94, 0.27), (1., 1.)] {
        let point = surface.point([u * sweep.abs(), v * section]).ok_or("Expected a torus point")?;
        print!("\t{u:.17e}\t{v:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
    }
    println!();
    Ok(())
}
