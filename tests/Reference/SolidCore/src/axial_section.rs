use solidcore::math::Point3;
use solidcore_ops::axial_section::{AxialPiece, Revolved, axial_section, holds_axis};

const TOL: f64 = 1e-8;

fn main() {
    let cylinder = Revolved::Cylinder { origin: [0.; 3], axis: Point3::Z.to_array(), radius: 2. };
    observe("cylinder", cylinder, Point3::ZERO,
        &[p(2., -2.), p(-2., 2.), p(2., 0.), p(2., 1e-10), p(-2., -2.), p(2., 2.), p(2., 1.)],
        |q| q.x < 0. || q.z < 0.25 || q.z > 1.25);
    observe("cone", Revolved::Cone { apex: p(0., 1.).to_array(), axis: Point3::Z.to_array(), half_angle: std::f64::consts::FRAC_PI_4 },
        Point3::ZERO, &[p(-2., 3.), p(2., 3.)], |q| q.x >= 0.);
    observe("sphere", Revolved::Sphere { centre: [0.; 3], radius: 2. },
        Point3::new(0., 0.25 * TOL, 0.), &[], |_| true);
    observe("torus", Revolved::Torus { centre: [0.; 3], axis: Point3::Z.to_array(), major: 3., minor: 1. },
        Point3::ZERO, &[p(3., 1.), p(4., 0.), p(3., -1.), p(2., 0.)], |q| q.x < 0. || q.z > 0.);
    let normal = [0., 1., 1e-5];
    println!("tilted-axis\t{}\t{}", u8::from(holds_axis(&cylinder, [0.; 3], normal, &[], TOL)),
        u8::from(holds_axis(&cylinder, [0.; 3], normal, &[[0., 0., -1000.], [0., 0., 1000.]], TOL)));
    observe("miss", cylinder, Point3::ZERO, &[p(2., -1.), p(2., 1.)], |_| false);
}

fn p(x: f64, z: f64) -> Point3 {
    Point3::new(x, 0., z)
}

fn observe(name: &str, support: Revolved, origin: Point3, cuts: &[Point3], contains: impl Fn(Point3) -> bool) {
    let cuts: Vec<_> = cuts.iter().map(|p| p.to_array()).collect();
    let pieces = axial_section(&support, origin.to_array(), Point3::Y.to_array(), &cuts, TOL, &cuts,
        |point| Ok::<_, ()>(contains(Point3::from(point)))).unwrap().unwrap();
    print!("{name}");
    for piece in pieces {
        let zero = [0.; 3];
        let (kind, start, end, center, radius) = match piece {
            AxialPiece::Line { start, end } => (0, start, end, zero, 0.),
            AxialPiece::Arc { centre, start, end } => (1, start, end, centre, Point3::from(start).distance(Point3::from(centre))),
            AxialPiece::Circle { centre, radius } => (2, zero, zero, centre, radius),
        };
        print!("\t{kind}");
        for value in start.into_iter().chain(end).chain(center).chain([radius]) {
            print!("\t{value:.17e}");
        }
    }
    println!();
}
