use solidcore::{eval::{Curve as EvalCurve, CurveEval}, math::Vec3};
use solidcore_ops::sweep::Curve;
use solidcore_record::brep::{Curve as Record, Frame, Surface};

const FRACTIONS: [f64; 6] = [0., 0.125, 0.375, 0.625, 0.875, 1.];

pub(super) fn run() {
    let line = Record::Line { start: [1., 2., 3.], end: [4., 6., 3.] };
    capture("line", &line, [-1., 2.]);
    capture("line-zero", &Record::Line { start: [1., 2., 3.], end: [1., 2., 3.] }, [-1., 2.]);
    capture("invalid-interval", &line, [1., 1.]);
    capture("reversed-interval", &line, [2., 1.]);
    capture("nonfinite-interval", &line, [0., f64::NAN]);

    let polyline = Record::Polyline { points: vec![[0.; 3], [5., 0., 0.], [5., 5., 0.], [0., 5., 2.]] };
    capture("polyline-partial", &polyline, [0.5, 2.25]);
    capture("polyline-full", &polyline, [0., 3.]);
    capture("polyline-joint", &polyline, [1., 2.]);
    capture("polyline-left", &polyline, [-0.5, 1.]);
    capture("polyline-right", &polyline, [2., 3.5]);
    let repeated = Record::Polyline { points: vec![[0.; 3], [0.; 3], [2., 0., 1.]] };
    capture("polyline-repeated", &repeated, [0., 2.]);

    let tau = std::f64::consts::TAU;
    let circle = Record::Circle { frame: rotated(), radius: 4. };
    capture("circle-arc", &circle, [0.5, 2.5]);
    capture("circle-full", &circle, [0., tau]);
    capture("circle-long", &circle, [0., 7.]);
    let mut skew = xy();
    skew.y_axis = [5e-10, 1., 0.];
    capture("circle-skew", &Record::Circle { frame: skew.clone(), radius: 1e6 }, [0., 2.]);

    let points = vec![[0.; 3], [2., 3., 0.], [5., -1., 1.], [8., 2., 0.]];
    let spline = Record::Spline { knots: vec![0., 0., 0., 0.5, 1., 1., 1.], points: points.clone() };
    capture("spline-full", &spline, [0., 1.]);
    capture("spline-cut", &spline, [0.2, 0.7]);
    capture("spline-cover", &spline, [-0.1, 1.1]);
    capture("spline-outside", &spline, [-0.1, 0.8]);
    capture("spline-snap", &spline, [-2e-12, 0.5 + 5e-12]);
    let unclamped = Record::Spline { knots: vec![-1., -0.5, 0., 0.5, 1., 1.5, 2.], points };
    capture("spline-unclamped", &unclamped, [0.1, 0.9]);
    capture("spline-unclamped-full", &unclamped, [0., 1.]);

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let quarter = Record::RationalSpline { knots: knots.clone(),
        homogeneous: vec![[10., 0., 0., 1.], [10. * w, 10. * w, 0., w], [0., 10., 0., 1.]] };
    capture("spline-rational", &quarter, [0.1, 0.9]);
    let nonpositive = Record::RationalSpline { knots,
        homogeneous: vec![[10., 0., 0., 1.], [10., 10., 0., -0.1], [0., 10., 0., 1.]] };
    capture("spline-signed", &nonpositive, [0.1, 0.9]);

    let ellipse = Record::Ellipse { frame: xy(), radii: [6., 3.] };
    capture("ellipse-cut", &ellipse, [0.3, 2.]);
    capture("ellipse-full", &ellipse, [0.3, 0.3 + tau]);
    capture("ellipse-long", &ellipse, [0., tau + 0.01]);
    capture("ellipse-two-turns", &ellipse, [0.3, 0.3 + 2. * tau]);
    capture("ellipse-narrow", &ellipse, [0.3, 0.3 + 5e-9]);
    capture("ellipse-near-full", &ellipse, [0.3, 0.3 + tau - 1e-5]);
    capture("ellipse-small-excess", &ellipse, [0.3, 0.3 + tau + 1e-4]);
    let tilted = Record::Ellipse { frame: rotated(), radii: [6., 3.] };
    capture("ellipse-seam", &tilted, [5.8, 7.3]);
    capture("ellipse-negative", &tilted, [-7.3, -5.8]);
    capture("ellipse-skew", &Record::Ellipse { frame: skew, radii: [6., 3.] }, [0.3, 2.]);

    let trace = Record::SurfaceIntersection {
        surfaces: [Box::new(Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] }),
            Box::new(Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 0., 1.] })],
        leader: Box::new(line), tolerance: 1e-6,
    };
    capture("intersection", &trace, [0., 1.]);
}

fn capture(name: &str, record: &Record, interval: [f64; 2]) {
    let Ok(pieces) = Curve::from_record(record, interval) else {
        super::row(&format!("sweep-record-{name}"), [0.]);
        return;
    };
    let mut row = vec![1., pieces.len() as f64];
    for piece in pieces {
        match piece {
            Curve::Line { start, end } => {
                row.extend([0., 1., 0., 1.]);
                for s in FRACTIONS { row.extend([0, 1, 2].map(|i| start[i] + s * (end[i] - start[i]))); }
            }
            Curve::Arc { center, axis, reference, radius, start, end } => {
                row.extend([1., 2., start, end]);
                let center = Vec3::from_array(center);
                let x = Vec3::from_array(reference);
                let y = Vec3::from_array(axis).cross(x);
                for s in FRACTIONS {
                    let angle = start + s * (end - start);
                    let point = center + x * (radius * angle.cos()) + y * (radius * angle.sin());
                    row.extend([point.x, point.y, point.z]);
                }
            }
            Curve::Nurbs { degree, points, knots } => {
                let lo = knots[0];
                let hi = *knots.last().unwrap();
                row.extend([2., degree as f64, lo, hi]);
                let homogeneous = points.iter().map(|p| [p[0] * p[3], p[1] * p[3], p[2] * p[3], p[3]]).collect();
                let evaluator = CurveEval::new(&EvalCurve::RationalSpline { knots, homogeneous }).unwrap();
                for s in FRACTIONS {
                    let point = evaluator.point(lo + s * (hi - lo)).unwrap();
                    row.extend([point.x, point.y, point.z]);
                }
            }
        }
    }
    // A returned curve with a nonfinite witness cannot be a geometric path.
    if row.iter().all(|value| value.is_finite()) {
        super::row(&format!("sweep-record-{name}"), row);
    } else {
        super::row(&format!("sweep-record-{name}"), [2.]);
    }
}

fn xy() -> Frame {
    Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }
}

fn rotated() -> Frame {
    Frame { origin: [1., 2., 3.], x_axis: [0., 1., 0.], y_axis: [0., 0., 1.] }
}
