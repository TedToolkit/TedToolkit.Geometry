use solidcore::{Kernel, Result, geom::{extent1d::Extent1d, vector3d::Vec3}, nurbs::math::gamma};

// Expose only the input fields used by the pinned private implementation.
// The placement axes follow the same unit-axis contract as the kernel.
struct Placement(Vec3, Vec3);
impl Placement {
    fn origin(&self) -> Vec3 { self.0 }
    fn z_axis(&self) -> Vec3 { self.1 }
}

struct Plane(Placement);
impl Plane {
    fn position(&self) -> &Placement { &self.0 }
}

struct Revolution { position: Placement }
struct Sphere { base: Revolution }
struct Cone { rev: Revolution, radius: f64, slope: f64 }
impl Cone {
    fn base_radius(&self) -> f64 { self.radius }
    fn tan_semi_angle(&self) -> f64 { self.slope }
}

struct Torus { base: Revolution, major_radius: f64, minor_radius: f64 }
struct Step(Box<Surface>);
impl Step {
    fn surface(&self) -> Option<&Surface> { Some(&self.0) }
}

enum Surface { Plane(Plane), Sphere(Sphere), Cone(Cone), Torus(Torus), Step(Step) }
use Surface as SurfaceKind;
impl Surface {
    fn kind(&self) -> &SurfaceKind { self }
}

enum Curve {
    Circle { height: f64, radius: f64 },
    Line,
    NoHull,
}

impl Curve {
    fn hull_breaks(&self, a: f64, b: f64) -> Result<Option<Vec<f64>>> {
        let mut cuts = vec![a];
        match self {
            Self::NoHull => return Ok(None),
            Self::Line => (),
            Self::Circle { .. } => cuts.extend((1..4).map(|i| f64::from(i) * std::f64::consts::FRAC_PI_2)
                .filter(|&x| a < x && x < b)),
        }
        cuts.push(b);
        Ok(Some(cuts))
    }

    fn piece_ball(&self, a: f64, b: f64) -> Result<Option<(Vec3, f64)>> {
        match self {
            Self::NoHull => Ok(None),
            Self::Line => Ok(Some((Vec3::X * (0.5 * (a + b)), (0.5 * (b - a)) * (1. + gamma(4))))),
            Self::Circle { height, radius } => {
                // A circular arc up to a quarter turn lies inside the ball about the
                // chord midpoint with half the chord as radius. Widen for the input's rounding.
                let (sine, cosine) = (0.5 * (a + b)).sin_cos();
                let half = 0.5 * (b - a);
                let middle = radius * half.cos();
                let center = Vec3::new(middle * cosine, middle * sine, *height);
                let size = *radius + height.abs();
                Ok(Some((center, radius * half.sin() + gamma(12) * size)))
            }
        }
    }
}

include!(concat!(env!("OUT_DIR"), "/normal_cone.rs"));

fn main() -> Result<()> {
    let frame = |origin| Revolution { position: Placement(origin, Vec3::Z) };
    let plane = Surface::Plane(Plane(Placement(Vec3::ZERO, Vec3::Z)));
    let sphere = Surface::Sphere(Sphere { base: frame(Vec3::new(1., 2., 3.)) });
    let cylinder = Surface::Cone(Cone { rev: frame(Vec3::ZERO), radius: 2., slope: 0. });
    let cone = Surface::Cone(Cone { rev: frame(Vec3::ZERO), radius: 2., slope: -1. / 3. });
    let torus = Surface::Torus(Torus { base: frame(Vec3::ZERO), major_radius: 3., minor_radius: 1. });
    let horn = Surface::Torus(Torus { base: frame(Vec3::ZERO), major_radius: 1., minor_radius: 1. });
    let step = Surface::Step(Step(Box::new(Surface::Plane(Plane(Placement(Vec3::ZERO, Vec3::Z))))));
    let sphere_center = Vec3::new(1., 2., 3.);
    for (name, surface, center, radius) in [
        ("plane", &plane, Vec3::new(9., -2., 1.), 8.),
        ("sphere", &sphere, sphere_center + Vec3::new(2., 0., 0.), 0.1),
        ("cylinder", &cylinder, Vec3::new(1.2, 1.6, 0.7), 0.05),
        ("cone", &cone, Vec3::new(1.5, 0., 1.5), 0.05),
        ("cone-beyond-apex", &cone, Vec3::new(1., 0., 9.), 0.05),
        ("torus", &torus, Vec3::new(3.6, 0., 0.8), 0.05),
        ("torus-inner", &torus, Vec3::new(2., 0., 0.), 0.05),
        ("step", &step, Vec3::Z, 0.1),
        ("zero-radius", &sphere, sphere_center + Vec3::X * 2., 0.),
        ("center", &sphere, sphere_center + Vec3::X, 1.),
        ("axis", &cylinder, Vec3::Z, 0.1),
        ("apex-height", &cone, Vec3::new(0.1, 0., 5.99), 0.05),
        ("horn", &horn, Vec3::X * 2., 0.05),
        ("wide", &torus, Vec3::X * 3.1, 0.06),
        ("invalid", &plane, Vec3::ZERO, -0.1),
    ] {
        print!("{name}");
        if let Some(cone) = surface.normal_cone_in_ball(center, radius) {
            print!("\t1\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", cone.axis.x, cone.axis.y, cone.axis.z, cone.half_angle);
        } else {
            print!("\t0");
        }
        println!();
    }
    let kernel = Kernel::default();
    let full = Extent1d::from_min_max(0., std::f64::consts::TAU);
    let line = Extent1d::from_min_max(0., 1.);
    let unit_sphere = Surface::Sphere(Sphere { base: frame(Vec3::ZERO) });
    let wall = Surface::Plane(Plane(Placement(Vec3::ZERO, Vec3::Y)));
    for (name, height, tolerance) in [
        ("reach-equator", 0.0_f64, 1e-5),
        ("reach-mid-latitude", 0.5, 1e-5),
        ("reach-high-latitude", 0.9, 1e-5),
        ("reach-narrow-crossing", 0.999, 1e-5),
        ("reach-near-touch", 1. - 1e-9, 1e-5),
        ("reach-zero-tolerance", 0., 0.),
    ] {
        let circle = Curve::Circle { height, radius: (1. - height * height).sqrt() };
        print_reach(name, intersection_reach(&kernel, &circle, &full, &plane, &unit_sphere, tolerance)?);
    }
    print_reach("reach-planes", intersection_reach(&kernel, &Curve::Line, &line, &plane, &wall, 1e-5)?);
    print_reach("reach-no-hull", intersection_reach(&kernel, &Curve::NoHull, &line, &plane, &wall, 1e-5)?);
    Ok(())
}

fn print_reach(name: &str, reach: Option<f64>) {
    match reach {
        Some(value) => println!("{name}\t1\t{value:.17e}"),
        None => println!("{name}\t0"),
    }
}
