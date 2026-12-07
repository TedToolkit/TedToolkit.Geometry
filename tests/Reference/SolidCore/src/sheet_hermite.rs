use std::f64::consts::{FRAC_1_SQRT_2, PI};

use solidcore_ops::develop::hermite::{cubic, fourth, nodes, remainder, smooth_pieces};
use solidcore_record::{Seg2, Vec2, brep::{Curve, Frame, Surface}};

pub(super) fn run() {
    let frame = Frame { origin: [0., 3., 4.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let line = Curve::Line { start: [1., 2., 2.], end: [4., 6., 2.] };
    let quarter = Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[1., 0., 0., 1.], [FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0., FRAC_1_SQRT_2], [0., 1., 0., 1.]],
    };
    let polynomial = Curve::Spline {
        knots: vec![0., 0., 0., 0., 0.5, 0.5, 0.5, 1., 1., 1., 1.],
        points: vec![[0., 0., 0.], [1., 0., 0.], [2., 0.75, 0.], [3., 1., 0.],
            [3., 2., 0.5], [4., 2., 2.], [5., 3., 2.]],
    };
    let nonclamped = Curve::Spline {
        knots: vec![0., 1., 2., 3., 4., 5., 6., 7.],
        points: vec![[0., 0., 0.], [2., 1., 1.], [4., 4., -1.], [6., 2., 1.], [8., 0., 0.]],
    };
    for (name, curve, span) in [
        ("line", line.clone(), [0., 1.]),
        ("extended-line", line.clone(), [-0.5, 1.5]),
        ("circle", Curve::Circle { frame: frame.clone(), radius: 2. }, [-0.25, 1.]),
        ("ellipse", Curve::Ellipse { frame, radii: [0.75, 2.5] }, [0.2, PI]),
        ("polyline", Curve::Polyline { points: vec![[1., 0., 0.], [1., 4., 0.], [3., 4., 0.], [5., 4., 2.]] }, [0.25, 2.4]),
        ("quarter", quarter.clone(), [0., 1.]),
        ("quarter-trimmed", quarter.clone(), [0.125, 0.75]),
        ("polynomial", polynomial.clone(), [0.2, 0.9]),
        ("nonclamped", nonclamped, [2.25, 4.75]),
    ] {
        let pieces = smooth_pieces(&curve, span).unwrap_or_else(|| panic!("missing smooth spans for {name}"));
        let mut row = vec![pieces.len() as f64];
        for piece in &pieces {
            let [a, b] = piece.span();
            row.extend([a, b]);
            row.extend(piece.rates());
            row.push(piece.slack());
            for t in [a, (a + b) * 0.5, b] {
                let (p, d) = piece.at(t).unwrap();
                row.extend([p.x, p.y, p.z, d.x, d.y, d.z]);
            }
        }
        super::row(&format!("sheet-hermite-{name}"), row);
    }

    let plane = |y| Box::new(Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: y });
    let trace = Curve::SurfaceIntersection { surfaces: [plane([0., 1., 0.]), plane([0., 0., 1.])],
        leader: Box::new(line), tolerance: 1e-6 };
    let signed = Curve::RationalSpline { knots: vec![0., 0., 1., 1.], homogeneous: vec![[1., 0., 0., 1.], [-1., -1., 0., -1.]] };
    let broken = Curve::Spline { knots: vec![0., 0., 0.5, 0.5, 1., 1.],
        points: vec![[0., 0., 0.], [1., 0., 0.], [3., 0., 0.], [4., 0., 0.]] };
    let far = Curve::Spline { knots: vec![0., 0., 1., 1.], points: vec![[0., 0., 0.], [1e12 + 1., 0., 0.]] };
    super::row("sheet-hermite-refusals", [
        f64::from(smooth_pieces(&trace, [0., 1.]).is_none()),
        f64::from(smooth_pieces(&quarter, [-0.1, 1.]).is_none()),
        f64::from(smooth_pieces(&signed, [0.1, 0.2]).is_none()),
        f64::from(smooth_pieces(&broken, [0., 1.]).is_none()),
        f64::from(smooth_pieces(&far, [0., 1.]).is_none()),
    ]);

    let supported = smooth_pieces(&quarter, [0., 1.]).unwrap();
    let piece = &supported[0];
    let mut row = Vec::new();
    for (map, tolerance, squared) in [([1., 0., 0., 0.], 1e-5, false), ([2., 2., 0., 0.], 1e-5, true)] {
        let f4 = fourth(piece.rates(), map);
        let bound = |a, b| Some(remainder(b - a, f4));
        let ts = nodes(bound, [0., 1.], tolerance).unwrap();
        row.extend([f4, remainder(1. / 16., f4), remainder(1. / 32., f4), ts.len() as f64]);
        row.extend(ts.iter().copied());
        for pair in ts.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let (p, d) = piece.at(a).unwrap();
            let (q, e) = piece.at(b).unwrap();
            let mapped = |p: solidcore_record::Vec3, d: solidcore_record::Vec3| {
                if squared { (Vec2::new(p.x * p.x, p.y * p.y), Vec2::new(2. * p.x * d.x, 2. * p.y * d.y)) }
                else { (Vec2::new(p.x, p.y), Vec2::new(d.x, d.y)) }
            };
            let (p0, d0) = mapped(p, d);
            let (p3, d3) = mapped(q, e);
            let Seg2::Cubic { p0, p1, p2, p3 } = cubic(p0, d0, p3, d3, b - a) else { unreachable!() };
            for point in [p0, p1, p2, p3] { row.extend([point.x, point.y]); }
        }
    }
    super::row("sheet-hermite-cubics", row);

    let asymmetric = nodes(|a, b| (b - a <= if b <= 0.5 { 0.25 } else { 0.5 }).then_some(0.), [0., 1.], 0.).unwrap();
    let budget = nodes(|a, b| Some(b - a), [0., 1.], 2_f64.powi(-14)).unwrap();
    let mut row = vec![asymmetric.len() as f64];
    row.extend(asymmetric);
    row.extend([budget.len() as f64, budget[8192],
        f64::from(nodes(|a, b| Some(b - a), [0., 1.], 2_f64.powi(-15)).is_none()),
        f64::from(nodes(|_, _| None, [1., f64::from_bits(1.0_f64.to_bits() + 1)], 0.).is_none())]);
    super::row("sheet-hermite-subdivision", row);
}
