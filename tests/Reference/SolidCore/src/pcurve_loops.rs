use solidcore::eval::{Curve, Curve2, Frame, Surface, form, pcurve::{EdgeUse, eval_d1, pcurves_within}};
use std::{error::Error, f64::consts::{FRAC_PI_2, PI, TAU}};

const O: [f64; 3] = [0., 0., 0.];
const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const UNIT: [f64; 2] = [0., 1.];
const TURN: [f64; 2] = [0., TAU];
const MERIDIAN: [f64; 2] = [-FRAC_PI_2, FRAC_PI_2];

fn frame(origin: [f64; 3], x_axis: [f64; 3], y_axis: [f64; 3]) -> Frame {
    Frame { origin, x_axis, y_axis }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn circle(frame: Frame, radius: f64) -> Curve { Curve::Circle { frame, radius } }

fn edge(edge: u32, curve: &Curve, interval: [f64; 2], forward: bool) -> EdgeUse<'_> {
    EdgeUse { edge, curve, interval, forward, tolerance: 0., given: None }
}

fn uv_segment(start: [f64; 2], end: [f64; 2]) -> Curve2 {
    Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![start, end] }
}

fn observe(name: &str, surface: &Surface, uses: Vec<EdgeUse<'_>>, tolerance: f64,
    domain: Option<[[f64; 2]; 2]>) -> Result<(), Box<dyn Error>> {
    print!("{name}");
    match pcurves_within(surface, &[uses], tolerance, domain) {
        Ok(result) => {
            print!("\t1");
            for curve in &result[0] {
                let [a, b] = curve.interval().ok_or("missing curve interval")?;
                print!("\t{a:.17e}\t{b:.17e}");
                for f in [0., 0.125, 0.375, 0.625, 0.875, 1.] {
                    let t = if f == 1. { b } else { a + f * (b - a) };
                    let ([u, v], [du, dv]) = eval_d1(curve, t).ok_or("pcurve evaluation failed")?;
                    print!("\t{u:.17e}\t{v:.17e}\t{du:.17e}\t{dv:.17e}");
                }
            }
            println!();
        }
        Err(_) => println!("\t0"),
    }
    Ok(())
}

pub fn run() -> Result<(), Box<dyn Error>> {
    let surface = Surface::Cylinder { frame: frame(O, X, Y), radius: 3. };
    let low = circle(frame(O, X, Y), 3.);
    let high = circle(frame([0., 0., 4.], X, Y), 3.);
    let seam = line([3., 0., 0.], [3., 0., 4.]);
    let boundary = || vec![edge(0, &low, TURN, true), edge(1, &seam, UNIT, true),
        edge(2, &high, TURN, false), edge(1, &seam, UNIT, false)];
    for index in 0..4 {
        let mut uses = boundary();
        uses.rotate_left(index);
        observe(&format!("cylinder-{index}"), &surface, uses, 1e-9, None)?;
    }
    let (spline, _) = form::surface(&surface, [TURN, [0., 4.]]).ok_or("cylinder form")?;
    let (bottom, a) = form::curve(&low, TURN).ok_or("low rim")?;
    let (top, b) = form::curve(&high, TURN).ok_or("high rim")?;
    observe("spline-cylinder", &spline, vec![edge(0, &bottom, a, true), edge(1, &seam, UNIT, true),
        edge(2, &top, b, false), edge(1, &seam, UNIT, false)], 1e-7, Some([[0., 4.], [0., 4.]]))?;

    let sphere = Surface::Sphere { frame: frame(O, X, Y), radius: 6. };
    let meridian = circle(frame(O, X, Z), 6.);
    for i in 0..4 {
        let t = if i % 2 == 0 { MERIDIAN } else { [-FRAC_PI_2 + 1e-9, FRAC_PI_2 - 1e-9] };
        observe(&format!("sphere-{i}"), &sphere, vec![edge(0, &meridian, t, i < 2), edge(0, &meridian, t, i >= 2)], 1e-7, None)?;
    }
    let west = circle(frame(O, [0., -1., 0.], Z), 6.);
    for (index, u) in [[0., 1.5 * PI], [-FRAC_PI_2, 0.]].into_iter().enumerate() {
        for flip in [false, true] {
            observe(&format!("lune-{}", 2 * index + usize::from(flip)), &sphere,
                vec![edge(0, &meridian, MERIDIAN, !flip), edge(1, &west, MERIDIAN, flip)],
                1e-7, Some([u, MERIDIAN]))?;
        }
    }

    torus("torus", frame(O, X, Y), [10., 0., 0.], Z)?;
    torus("placed-torus", frame([1., 2., 3.], [0., 0.6, 0.8], [0., -0.8, 0.6]), [1., 8., 11.], X)?;
    authored(&spline, &seam)?;
    planar()?;
    Ok(())
}

fn torus(name: &str, frame: Frame, center: [f64; 3], z_axis: [f64; 3]) -> Result<(), Box<dyn Error>> {
    let tube_frame = Frame { origin: center, x_axis: frame.x_axis, y_axis: z_axis };
    let around = circle(frame.clone(), 12.);
    let tube = circle(tube_frame, 2.);
    let surface = Surface::Torus { frame, major_radius: 10., minor_radius: 2., tube_start: 0. };
    observe(name, &surface, vec![edge(0, &around, TURN, true), edge(1, &tube, TURN, true),
        edge(0, &around, TURN, false), edge(1, &tube, TURN, false)], 1e-9, None)
}

fn authored(surface: &Surface, seam: &Curve) -> Result<(), Box<dyn Error>> {
    let cubic = Curve2::Spline { knots: vec![0., 0., 0., 0., 1., 1., 1., 1.],
        points: vec![[3.5, 0.2], [4.5625, 0.4], [3.5, 0.6], [3.5, 0.8]] };
    let back = uv_segment([3.5, 0.8], [3.5, 0.2]);
    observe_given("authored-cubic", surface, seam, &[cubic, back])?;
    for (name, a, b, gap) in [("authored-crossing", 3., 5., 0.), ("authored-overrun", 3.9996, 7.9996, 0.),
        ("authored-rounded", 3.99999985, 7.99999985, 5e-7)] {
        let sides = [uv_segment([a, 0.2], [b, 0.2]), uv_segment([b, 0.2], [b, 0.8]),
            uv_segment([b, 0.8], [a, 0.8]), uv_segment([a + gap, 0.8], [a + gap, 0.2])];
        observe_given(name, surface, seam, &sides)?;
    }
    let weighted = Curve2::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[4.3, 0.2, 1.], [2.35, 0.25, 0.5], [10., 1.6, 2.]] };
    observe_given("authored-rational", surface, seam, &[weighted, uv_segment([5., 0.8], [4.3, 0.2])])?;
    let wrong = Curve2::Spline { knots: vec![0., 0., 2., 2.], points: vec![[0., 0.], [0., 1.]] };
    observe_given("authored-interval", surface, seam, &[wrong])?;
    Ok(())
}

fn observe_given(name: &str, surface: &Surface, seam: &Curve, curves: &[Curve2]) -> Result<(), Box<dyn Error>> {
    let uses = curves.iter().enumerate().map(|(i, curve)| EdgeUse {
        given: Some(curve), ..edge(i as u32, seam, UNIT, true)
    }).collect();
    observe(name, surface, uses, 1e-7, None)
}

fn planar() -> Result<(), Box<dyn Error>> {
    let patch = Surface::Spline {
        u_knots: vec![2., 2., 5., 5.], v_knots: vec![-1., -1., 3., 3.],
        points: vec![vec![[1., 2., 3.], [3., 6., 3.]], vec![[7., 2., 3.], [9., 6., 3.]]],
    };
    let spline = Curve::Spline { knots: vec![0., 0., 0., 0., 1., 1., 1., 1.],
        points: vec![[2., 2.5, 3.], [6., 3., 3.], [2., 5., 3.], [7., 5., 3.]] };
    observe("affine-patch", &patch, vec![edge(0, &spline, UNIT, true)], 1e-7, None)?;
    let plane = Surface::PlaneThrough { origin: [1., 2., 3.], u_point: [3., 2., 3.], v_point: [1., 2., 7.] };
    let off = Curve::Spline { knots: vec![0., 0., 0., 0., 1., 1., 1., 1.],
        points: vec![[1., 2., 3.], [2., 2.0001, 4.], [3., 2.0001, 5.], [4., 2., 6.]] };
    observe("face-reach", &plane, vec![edge(0, &off, UNIT, true)], 1e-5, None)?;
    observe("edge-reach", &plane, vec![EdgeUse { tolerance: 2e-4, ..edge(0, &off, UNIT, true) }], 1e-5, None)
}
