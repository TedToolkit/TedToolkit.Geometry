use solidcore::eval::{Curve, Curve2, Frame, Surface, form, pcurve::{EdgeUse, eval_d1, exact_pcurves}};
use std::{error::Error, f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU}};

const O: [f64; 3] = [0., 0., 0.];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const UNIT: [f64; 2] = [0., 1.];

fn frame(origin: [f64; 3], x_axis: [f64; 3], y_axis: [f64; 3]) -> Frame {
    Frame { origin, x_axis, y_axis }
}

fn xy() -> Frame { frame(O, X, Y) }

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn circle(frame: Frame, radius: f64) -> Curve { Curve::Circle { frame, radius } }

fn observe(name: &str, surface: &Surface, curve: &Curve, interval: [f64; 2],
    domain: Option<[[f64; 2]; 2]>, forward: bool) -> Result<(), Box<dyn Error>> {
    let uses = vec![EdgeUse { edge: 0, curve, interval, forward, tolerance: 0., given: None }];
    let output = exact_pcurves(surface, &[uses], 1e-8, domain)?;
    print!("{name}");
    if let Some(pc) = &output[0][0] {
        let kind = if matches!(pc, Curve2::RationalSpline { .. }) { 2 } else { 1 };
        print!("\t{kind}");
        let [a, b] = pc.interval().ok_or("missing pcurve interval")?;
        print!("\t{a:.17e}\t{b:.17e}");
        for fraction in [0., 0.125, 0.375, 0.625, 0.875, 1.] {
            let t = if fraction == 1. { b } else { a + (b - a) * fraction };
            let ([u, v], [du, dv]) = eval_d1(pc, t).ok_or("pcurve evaluation failed")?;
            print!("\t{u:.17e}\t{v:.17e}\t{du:.17e}\t{dv:.17e}");
        }
        println!();
    } else {
        println!("\t0");
    }
    Ok(())
}

pub fn run() -> Result<(), Box<dyn Error>> {
    let plane = Surface::PlaneThrough { origin: [1., 2., 3.], u_point: [3., 2., 3.], v_point: [1., 2., 7.] };
    observe("plane-line", &plane, &line([2., 2., 4.], [5., 2., 11.]), [-1., 3.], None, false)?;
    observe("plane-polyline", &plane, &Curve::Polyline {
        points: vec![[1., 2., 3.], [3., 2., 3.], [3., 2., 7.], [5., 2., 9.]],
    }, [0.5, 3.], None, true)?;
    observe("plane-cubic", &plane, &Curve::Spline {
        knots: vec![0., 0., 0., 0., 2., 2., 2., 2.],
        points: vec![[1., 2., 3.], [4., 2., 3.], [2., 2., 6.], [5., 2., 8.]],
    }, [0.5, 1.5], None, true)?;
    let w = FRAC_1_SQRT_2;
    observe("plane-rational", &plane, &Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[3., 2., 3., 1.], [3. * w, 2. * w, 5. * w, w], [1., 2., 5., 1.]],
    }, [0.125, 0.875], None, true)?;
    let floor = Surface::Plane { origin: O, u_axis: X, v_axis: Y };
    let (a, b) = (0.013209624271103393, 1.2985843833752286);
    observe("rounded-end", &floor, &Curve::Spline {
        knots: vec![a, a, a, b, b, b], points: vec![O, [1., 2., 0.], [3., 1., 0.]],
    }, [a, b], None, true)?;
    observe("off-plane", &floor, &line(O, [1., 1., 0.001]), UNIT, None, true)?;
    observe("plane-circle", &floor, &circle(xy(), 2.), UNIT, None, true)?;

    let cylinder = Surface::Cylinder { frame: xy(), radius: 2. };
    observe("cylinder-parallel", &cylinder, &circle(frame([0., 0., 0.75], Y, X), 2.),
        [0.3, 3.2], None, false)?;
    observe("cylinder-ruling", &cylinder, &line([2., 0., 2.], [2., 0., -2.]), [0.2, 0.8], None, true)?;
    observe("oblique-cylinder", &cylinder, &line([2., 0., 0.], [0., 2., 1.]), UNIT, None, true)?;
    let cone = Surface::Cone { frame: xy(), radius_at_origin: 2., half_angle: std::f64::consts::FRAC_PI_4 };
    observe("cone-ruling", &cone, &line([0., 0., -2.], [4., 0., 2.]), UNIT, None, true)?;

    let sphere = Surface::Sphere { frame: xy(), radius: 5. };
    observe("sphere-meridian", &sphere, &circle(frame(O, Y, Z), 5.),
        [-FRAC_PI_2, FRAC_PI_2], None, true)?;
    let torus = Surface::Torus { frame: xy(), major_radius: 5., minor_radius: 1., tube_start: 0.2 };
    observe("torus-meridian", &torus, &circle(frame([5., 0., 0.], X, Z), 1.),
        [0.3, 0.3 + TAU], None, true)?;
    observe("torus-parallel", &torus, &circle(frame([0., 0., 1.], X, Y), 5.),
        [0.5, 3.], None, true)?;

    let patch = Surface::Spline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        points: vec![vec![O, Y], vec![X, [1., 1., 0.]]],
    };
    observe("spline-diagonal", &patch, &line([0.25, 0., 0.], [0.75, 1., 0.]), UNIT, Some([UNIT, UNIT]), true)?;
    let (band, bounds) = form::surface(&cylinder, [[0., TAU], [-2., 2.]]).ok_or("cylinder form")?;
    let (rim, range) = form::curve(&circle(frame([0., 0., -2.], X, Y), 2.), [0., TAU]).ok_or("rim form")?;
    observe("closed-rim", &band, &rim, range, Some(bounds), true)?;
    let (reversed, range) = form::curve(&circle(frame([0., 0., -2.], X, [0., -1., 0.]), 2.), [0., TAU])
        .ok_or("reversed rim form")?;
    observe("closed-rim-reversed", &band, &reversed, range, Some(bounds), false)?;
    Ok(())
}
