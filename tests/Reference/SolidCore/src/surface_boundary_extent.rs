use solidcore::eval::{Curve, Frame, Surface, form::extent};
use std::{error::Error, f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU}};

type Use<'a> = (&'a Curve, [f64; 2], bool);
const ZERO: [f64; 3] = [0., 0., 0.];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const TURN: [f64; 2] = [0., TAU];
const MERIDIAN: [f64; 2] = [-FRAC_PI_2, FRAC_PI_2];

pub fn run() -> Result<(), Box<dyn Error>> {
    let cylinder = Surface::Cylinder { frame: frame(ZERO, X, Y), radius: 20. };
    cylinder_loops(&cylinder)?;
    let cut = Curve::Ellipse {
        frame: frame([0., 0., 30.], [FRAC_1_SQRT_2, 0., FRAC_1_SQRT_2], Y),
        radii: [20. * 2f64.sqrt(), 20.],
    };
    for (name, range) in [("extrema", [0.1, 0.1 + TAU]), ("winding", [0., 33. * TAU]), ("too-many-turns", [0., 1e6 * TAU])] {
        read(name, &cylinder, &[vec![(&cut, range, true)]], 1e-9)?;
    }
    sphere_loops()?;
    pole_row()?;
    dome()?;
    torus_and_cone()?;
    Ok(())
}

fn frame(origin: [f64; 3], x_axis: [f64; 3], y_axis: [f64; 3]) -> Frame { Frame { origin, x_axis, y_axis } }

fn circle(origin: [f64; 3], x: [f64; 3], y: [f64; 3], radius: f64) -> Curve {
    Curve::Circle { frame: frame(origin, x, y), radius }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn vertical(curve: &Curve, forward: bool) -> Use<'_> { (curve, [0., 1.], forward) }

fn read(name: &str, surface: &Surface, loops: &[Vec<Use<'_>>], reach: f64) -> Result<(), Box<dyn Error>> {
    if let Some([u, v]) = extent(surface, loops, reach)? {
        println!("{name}\t1\t{:.17}\t{:.17}\t{:.17}\t{:.17}", u[0], u[1], v[0], v[1]);
    } else {
        println!("{name}\t0");
    }
    Ok(())
}

fn cylinder_loops(surface: &Surface) -> Result<(), Box<dyn Error>> {
    let (r, h) = (20., 60.);
    let seam = -10f64.to_radians();
    let at = |a: f64, z| [r * a.cos(), r * a.sin(), z];
    let ring = |z| circle([0., 0., z], [seam.cos(), seam.sin(), 0.], [-seam.sin(), seam.cos(), 0.], r);
    let (bottom, top) = (ring(0.), ring(h));
    let side = line(at(seam, 0.), at(seam, h));
    let (a, b) = (15f64.to_radians(), 25f64.to_radians());
    let hole = Curve::Spline { knots: vec![0., 0., 1., 2., 3., 4., 4.],
        points: vec![at(a, 25.), at(b, 25.), at(b, 35.), at(a, 35.), at(a, 25.)] };
    read("hole", surface, &[vec![(&bottom, TURN, true), vertical(&side, true), (&top, TURN, false), vertical(&side, false)],
        vec![(&hole, [0., 4.], true)]], 1e-9)?;

    let (bottom, top) = (circle(ZERO, X, Y, r), circle([0., 0., h], X, Y, r));
    let down = line(at(0., 0.), at(0., h));
    for (index, back) in [0.01, 0.1, 0.5, 1.1].into_iter().enumerate() {
        let up = line(at(back * TAU, 0.), at(back * TAU, h));
        let boundary = vec![(&bottom, [0., (1. + back) * TAU], true), vertical(&up, true), (&top, [0., back * TAU], false),
            vertical(&down, false)];
        read(&format!("backtrack-{index}"), surface, &[boundary], 1e-9)?;
    }
    Ok(())
}

fn sphere_loops() -> Result<(), Box<dyn Error>> {
    let sphere = |radius| Surface::Sphere { frame: frame(ZERO, X, Y), radius };
    let meridian = |a: f64, r| circle(ZERO, [a.cos(), a.sin(), 0.], Z, r);
    let rim = circle(ZERO, X, Y, 15.);
    let south = circle(ZERO, X, [0., 0., -1.], 15.);
    let quarter = [0., FRAC_PI_2];
    read("hemisphere", &sphere(15.), &[vec![(&rim, quarter, false), (&south, quarter, true), (&south, quarter, false),
        (&rim, [FRAC_PI_2, TAU], false)]], 1e-9)?;
    let seam = meridian(0., 5.);
    let bore = |a: f64, d: f64| circle([d * a.cos(), d * a.sin(), 0.], Z, [-a.sin(), a.cos(), 0.], (25. - d * d).sqrt());
    let hole = bore(0.4, 4.8);
    let seam_loop = vec![(&seam, MERIDIAN, true), (&seam, MERIDIAN, false)];
    let hole_loop = vec![(&hole, TURN, false)];
    read("bore-seam-first", &sphere(5.), &[seam_loop.clone(), hole_loop.clone()], 1e-9)?;
    read("bore-hole-first", &sphere(5.), &[hole_loop, seam_loop], 1e-9)?;
    let drill = bore(0., 4.);
    let below = [-FRAC_PI_2, -0.6f64.asin()];
    let above = [0.6f64.asin(), FRAC_PI_2];
    let outer = [
        (&seam, below, true), (&drill, [PI, TAU], true), (&seam, above, true), (&seam, above, false),
        (&drill, [0., PI], true), (&seam, below, false),
    ];
    for k in 0..outer.len() {
        read(&format!("both-poles-{k}"), &sphere(5.), &[outer.iter().cycle().skip(k).take(outer.len()).copied().collect()], 1e-9)?;
    }
    for (i, (centre, width)) in [(0., 0.2), (0., 0.02), (PI, 0.2), (1., 0.5), (-0.05, 0.3), (6.2, 0.4)].into_iter().enumerate() {
        let (a, b) = (meridian(centre - width / 2., 10.), meridian(centre + width / 2., 10.));
        let loops = [
            vec![(&a, MERIDIAN, true), (&b, MERIDIAN, false)],
            vec![(&b, MERIDIAN, true), (&a, MERIDIAN, false)],
            vec![(&a, [0., FRAC_PI_2], true), (&b, MERIDIAN, false), (&a, [-FRAC_PI_2, 0.], true)],
            vec![(&b, [-FRAC_PI_2, 0.], false), (&a, MERIDIAN, true), (&b, [0., FRAC_PI_2], false)],
        ];
        for (j, l) in loops.into_iter().enumerate() {
            read(&format!("lune-{}", 4*i+j), &sphere(10.), &[l], 1e-9)?;
        }
    }
    let a = meridian(0.3, 0.05);
    let b = meridian(0.9, 0.05);
    read("thin", &sphere(0.05), &[vec![(&a, MERIDIAN, true), (&b, MERIDIAN, false)]], 0.2)?;
    Ok(())
}

fn dome() -> Result<(), Box<dyn Error>> {
    let profile = |sign| Curve::Spline { knots: vec![0., 0., 0., 1., 1., 1.],
        points: vec![ZERO, [0., 2. * sign, 0.], [1.5, 3. * sign, 0.]] };
    let (east, west) = (profile(1.), profile(-1.));
    let surface = Surface::PlacedRevolution {
        profile: Box::new(east.clone()), origin: ZERO, axis: X, forward: false,
        matrix: [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]],
    };
    let rim = circle([1.5, 0., 0.], Y, Z, 3.);
    read("dome", &surface, &[vec![vertical(&west, false), vertical(&east, true), (&rim, [PI, TAU], false)]], 1e-6)
}

fn pole_row() -> Result<(), Box<dyn Error>> {
    let (r, m) = (15., FRAC_1_SQRT_2);
    let ring = [([1., 0.], 1.), ([1., 1.], m), ([0., 1.], 1.), ([-1., 1.], m), ([-1., 0.], 1.),
        ([-1., -1.], m), ([0., -1.], 1.), ([1., -1.], m), ([1., 0.], 1.)];
    let controls = ring.iter().enumerate().map(|(i, ([cx, cy], wu))| {
        [([1., 0.], 1.), ([1., 1.], m), ([0., 1.], 1.)].into_iter().enumerate().map(|(j, ([rho, z], wv))| {
            let w = wu * wv;
            let spread = if j == 2 && i % 8 != 0 { if i % 2 == 0 { 1e-10 * r } else { -1e-10 * r } } else { 0. };
            [w * (cx * rho * r + spread), w * cy * rho * r, w * z * r, w]
        }).collect()
    }).collect();
    let hemisphere = Surface::RationalSpline { u_knots: vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.],
        v_knots: vec![0., 0., 0., 1., 1., 1.], homogeneous: controls };
    let a = circle(ZERO, Y, Z, r);
    let b = circle(ZERO, [-1., 0., 0.], Z, r);
    let rim = circle(ZERO, X, Y, r);
    let boundary = vec![(&a, [0., FRAC_PI_2], false), (&rim, [FRAC_PI_2, PI], true), (&b, [0., FRAC_PI_2], true)];
    read("pole-row", &hemisphere, std::slice::from_ref(&boundary), 1e-6)?;
    read("pole-row-exact", &hemisphere, &[boundary], 0.)
}

fn torus_and_cone() -> Result<(), Box<dyn Error>> {
    let torus = Surface::Torus { frame: frame(ZERO, X, Y), major_radius: 5., minor_radius: 1.5, tube_start: 0. };
    let ring = |v: f64| circle([0., 0., 1.5*v.sin()], X, Y, 5. + 1.5*v.cos());
    let tube = |u: f64| circle([5.*u.cos(), 5.*u.sin(), 0.], [u.cos(), u.sin(), 0.], Z, 1.5);
    let (a, b, left, right) = (ring(-0.4), ring(0.35), tube(0.4), tube(1.2));
    read("torus", &torus, &[vec![(&a, [0.4, 1.2], true), (&right, [-0.4, 0.35], true), (&b, [0.4, 1.2], false),
        (&left, [-0.4, 0.35], false)]], 1e-9)?;

    let cone = Surface::Cone { frame: frame(ZERO, X, Y), radius_at_origin: 2., half_angle: -0.4 };
    let apex = [0., 0., 2. / 0.4f64.tan()];
    let bottom = circle(ZERO, X, Y, 2.);
    let a = line([2.*0.2f64.cos(), 2.*0.2f64.sin(), 0.], apex);
    let b = line([2.*1.2f64.cos(), 2.*1.2f64.sin(), 0.], apex);
    read("cone", &cone, &[vec![(&bottom, [0.2, 1.2], true), vertical(&b, true), vertical(&a, false)]], 1e-9)
}
