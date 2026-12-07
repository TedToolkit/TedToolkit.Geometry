use std::f64::consts::{PI, TAU};

use solidcore::{
    Kernel,
    boolean::api_brep::{Boolean2d, Boolean2dOutcome, boolean_2d},
    eval::Frame,
    geom::extent1d::Extent1d,
    math::Point2,
    primitive::api_trim_ops::create_planar_faces,
    prism::{
        profile::{Loop2, Seg2, curve_on_frame, rational_curve},
        read::{Run, planar_pieces},
        sheet::sheet_regions,
    },
    topology::Brep,
};
use solidcore_record::brep::Curve;

const XY: Frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
const TOL: f64 = 1e-7;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let disc = sheet(&mut kernel, &[circle(3., -2., 4.)], 5.);
    read(&kernel, "disc", &disc, &XY);
    let below = Frame { origin: [1., 1., 11.], y_axis: [0., -1., 0.], ..XY };
    read(&kernel, "disc-below", &disc, &below);
    let tilted = Frame { y_axis: [0., 0.8, 0.6], ..XY };
    super::row("sheet-read-refusal-tilted", [f64::from(sheet_regions(&kernel, &disc, &tilted, TOL).is_err())]);

    let plate = sheet(&mut kernel, &rectangle(0., 0., 24., 20.), 0.);
    let right = sheet(&mut kernel, &[circle(17., 7., 2.)], 0.);
    let left = sheet(&mut kernel, &[circle(7., 11., 3.)], 0.);
    let perforated = combine(&mut kernel, plate, right, Boolean2d::Difference);
    let perforated = combine(&mut kernel, perforated, left, Boolean2d::Difference);
    read(&kernel, "holes", &perforated, &XY);

    let a = sheet(&mut kernel, &rectangle(5., 3., 8., 5.), 0.);
    let b = sheet(&mut kernel, &rectangle(-3., -2., -1., 2.), 0.);
    let separate = combine(&mut kernel, a, b, Boolean2d::Union);
    read(&kernel, "separate", &separate, &XY);

    let multi = Curve::Spline {
        knots: vec![0., 0., 0., 0., 0.5, 0.5, 0.5, 1., 1., 1., 1.],
        points: vec![[0., 0., 2.], [0.5, 1., 2.], [1., 1.25, 2.], [2., 0.5, 2.],
                     [3., 1., 2.], [3.5, 0.7, 2.], [4., 0., 2.]],
    };
    edge("spline-reversed", &multi, [0.12, 0.89], false, 0.);
    edge("conic-trim", &rational(&[[0., 0., 2.], [1., 3., 2.], [4., 1., 2.]], &[1., 0.8, 1.]),
        [0.19, 0.73], true, 0.);
    edge("rational-cubic-refused", &rational(&[[0., 0., 2.], [1., 2., 2.], [2., 1., 2.], [4., 0., 2.]],
         &[1., 0.35, 2., 1.]), [0., 1.], true, 0.);
    edge("retrace-refused", &rational(&[[0., 0., 2.], [5., 0., 2.], [-5., 0., 2.], [2., 0., 2.]],
         &[1., 1., 1., 1.]), [0., 1.], true, 0.);
    edge("off-plane-refused", &rational(&[[0., 0., 2.], [1., 3., 2.01], [4., 1., 2.]],
         &[1., 0.8, 1.]), [0., 1.], true, 0.);
    edge("endpoint-refused", &multi, [0.12, 0.89], false, 0.001);
}

fn rational(points: &[[f64; 3]], weights: &[f64]) -> Curve {
    Curve::RationalSpline {
        knots: std::iter::repeat_n(0., points.len()).chain(std::iter::repeat_n(1., points.len())).collect(),
        homogeneous: points.iter().zip(weights).map(|(p,w)| [p[0] * w, p[1] * w, p[2] * w, *w]).collect(),
    }
}

fn edge(name: &str, definition: &Curve, [lo, hi]: [f64; 2], forward: bool, endpoint_error: f64) {
    let kernel = Kernel::default();
    let curve = match definition {
        Curve::Spline { knots, points } => {
            let controls: Vec<_> = points.iter().map(|p| [p[0], p[1], p[2], 1.]).collect();
            rational_curve(knots, &controls)
        }
        Curve::RationalSpline { knots, homogeneous } => rational_curve(knots, homogeneous),
        _ => unreachable!(),
    }.unwrap();
    let mut ends = (if forward { [lo, hi] } else { [hi, lo] }).map(|t| curve.evaluate_point(&kernel, t).unwrap());
    ends[0].x += endpoint_error;
    let run = Run { curve: &curve, interval: Extent1d::from_min_max(lo, hi), forward, ends };
    let mut budget = 2_000_000;
    let mut values = Vec::new();
    if let Some(pieces) = planar_pieces(&kernel, &run, &XY, TOL, &mut budget, true) {
        values.push(1.);
        segments(&mut values, &pieces);
    } else {
        values.push(0.);
    }
    super::row(&format!("sheet-edge-{name}"), values);
}

fn sheet(kernel: &mut Kernel, segments: &[Seg2], level: f64) -> Brep {
    let curves: Vec<_> = segments.iter().map(|segment| curve_on_frame(kernel, &XY, level, segment).unwrap()).collect();
    create_planar_faces(kernel, &curves).unwrap()
}

fn combine(kernel: &mut Kernel, a: Brep, b: Brep, operation: Boolean2d) -> Brep {
    let Boolean2dOutcome::Result(body) = boolean_2d(kernel, a, b, operation).unwrap() else { panic!("unassigned sheet Boolean") };
    body
}

fn circle(x: f64, y: f64, radius: f64) -> Seg2 {
    Seg2::Arc { center: Point2::new(x, y), radius, start: 0., sweep: TAU }
}

fn rectangle(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Seg2> {
    let points = [Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)];
    (0..4).map(|i| Seg2::Line { a: points[i], b: points[(i + 1) % 4] }).collect()
}

fn read(kernel: &Kernel, name: &str, sheet: &Brep, frame: &Frame) {
    let read = sheet_regions(kernel, sheet, frame, TOL).unwrap();
    let mut values = vec![f64::from(read.touching), read.regions.len() as f64];
    for region in read.regions {
        values.push(region.holes.len() as f64);
        for Loop2 { segs } in std::iter::once(region.outer).chain(region.holes) {
            values.push(Loop2 { segs: segs.clone() }.signed_area().unwrap().value);
            segments(&mut values, &segs);
        }
    }
    super::row(&format!("sheet-read-{name}"), values);
}

fn segments(values: &mut Vec<f64>, segments: &[Seg2]) {
    values.push(segments.len() as f64);
    for segment in segments {
        let kind = match segment { Seg2::Line {..} => 0., Seg2::Arc {..} => 1., Seg2::Conic {..} => 2., _ => 3. };
        values.push(kind);
        for t in [0., 0.27, 0.61, 1.] {
            let p = segment.point_at(t);
            values.extend([p.x, p.y]);
        }
        if let Seg2::Arc { start, sweep, .. } = segment {
            values.extend([f64::from(*start > -PI && *start <= PI), *sweep]);
        } else if let Seg2::Conic { w, .. } = segment {
            values.push(*w);
        }
    }
}
