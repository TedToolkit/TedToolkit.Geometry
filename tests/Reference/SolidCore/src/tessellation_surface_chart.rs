#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/surface.rs"]
mod surface;

use crate::vec::VecExt as _;
use solidcore_record::brep::{Curve, Frame, Surface};

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    let frame = Frame { origin: [2., -1., 3.5], x_axis: [0.6, 0.8, 0.], y_axis: [0., 0., 1.] };
    let angles = [-0.4, 4.5];
    let heights = [-0.6, 2.5];
    let plane = Surface::Plane { origin: [2., -3., 4.], u_axis: [2., 1., -0.25], v_axis: [0.75, -1., 1.] };
    observe("plane", &plane, [[-2., 4.], [-1., 5.]]);
    let by_points = Surface::PlaneThrough { origin: [2., -3., 4.], u_point: [4., -2., 3.75], v_point: [2.75, -4., 5.] };
    observe("plane-points", &by_points, [[-2., 4.], [-1., 5.]]);
    let cylinder = Surface::Cylinder { frame: frame.clone(), radius: 2.5 };
    observe("cylinder", &cylinder, [angles, heights]);
    observe("empty-height", &cylinder, [angles, [2.5, 2.5]]);
    let cone = Surface::Cone { frame: frame.clone(), radius_at_origin: 2., half_angle: -0.25 };
    observe("cone", &cone, [angles, heights]);
    let sphere = Surface::Sphere { frame: frame.clone(), radius: 3.25 };
    observe("sphere", &sphere, [angles, [-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2]]);
    let torus = Surface::Torus { frame, major_radius: 5., minor_radius: 1.25, tube_start: 0.43 };
    observe("torus-phase", &torus, [angles, [-0.37, std::f64::consts::TAU + 2.4]]);
    let spline = Surface::Spline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        points: vec![vec![[0., 0., 0.], [0., 2., 0.1]], vec![[1., 0., 0.2], [1., 2., 0.6]]],
    };
    observe("spline", &spline, [[0.11, 0.89], [0.03, 0.81]]);
    let rational = Surface::RationalSpline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        homogeneous: vec![vec![[0., 0., 0., 1.], [0., 1., 0.05, 0.5]],
            vec![[1., 0., 0.2, 1.], [1.5, 3., 0.9, 1.5]]],
    };
    observe("rational", &rational, [[0.11, 0.89], [0.03, 0.81]]);
    let matrix = [[1.1, 0.2, 0., 0.], [0.1, 0.8, 0.3, 0.], [0., 0.15, 1.05, 0.], [2.4, -1.5, 0.7, 1.]];
    for (name, forward) in [("placed-profile-first", true), ("placed-angle-first", false)] {
        let placed = Surface::PlacedRevolution {
            profile: Box::new(Curve::Spline { knots: vec![-2., -2., 3., 3.], points: vec![[3., 0., 1.], [2., 0., 4.]] }),
            origin: [0., 0., 0.], axis: [0., 0., 1.], matrix, forward,
        };
        observe(name, &placed, if forward { [heights, angles] } else { [angles, heights] });
    }
    Ok(())
}

fn observe(name: &str, source: &Surface, domain: [[f64; 2]; 2]) {
    let mut row: Vec<_> = domain.into_iter().flatten().collect();
    if let Ok((evaluator, mapping)) = surface::eval_surface(source, domain) {
        row.push(1.);
        for (s, t) in [(0., 0.), (1., 1.), (0.13, 0.27), (0.39, 0.58), (0.7, 0.85), (0.4, 1.), (1., 0.)] {
            let uv = [domain[0][0] + (domain[0][1] - domain[0][0]) * s,
                domain[1][0] + (domain[1][1] - domain[1][0]) * t];
            let q = mapping.to_eval(uv);
            let (p, u, v) = evaluator.derivs(q[0], q[1]).expect("surface sample evaluates");
            let n = u.cross(v).normalized().unwrap_or(solidcore::Vec3::ZERO);
            row.extend(uv);
            row.extend(q);
            row.extend([p.x, p.y, p.z, u.x, u.y, u.z, v.x, v.y, v.z, n.x, n.y, n.z]);
        }
    } else {
        row.push(0.);
    }
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
