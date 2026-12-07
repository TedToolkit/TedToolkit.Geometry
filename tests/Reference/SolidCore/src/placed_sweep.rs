use solidcore_ops::{sweep::{sweep_placed, Curve, SweepFrame, SweepRoute}, Error};
use std::f64::consts::{FRAC_PI_2 as Q, PI, TAU};

const X: [f64; 3] = [1., 0., 0.];
const Y: [f64; 3] = [0., 1., 0.];
const Z: [f64; 3] = [0., 0., 1.];
const O: [f64; 3] = [0.; 3];

pub(super) fn run() {
    let section = [arc([0., 0.25, 0.1], X, Y, 0.35, 0., TAU)];
    let follow = SweepFrame::Follow;
    let translate = SweepFrame::Translate;
    let straight = [line([10., 0., 0.], [12., 0., 0.]), line([12., 0., 0.], [15., 0., 0.])];
    let weak = [line(O, [2., 1e-9, 0.]), line([2., 1e-9, 0.], [4., 0., 0.])];
    let shifted_circle = |c, start, end| arc(c, Z, [0., -1., 0.], 2., start, end);
    let open_arc = [shifted_circle([0., 2., 0.], 0., Q)];
    let double_arc = [open_arc[0].clone(), shifted_circle([0., 2., 0.], Q, PI)];
    let full_arc = [shifted_circle([0., 2., 0.], 0., TAU)];
    let bent = [line(O, [4., 0., 0.]), shifted_circle([4., 2., 0.], 0., 0.75)];
    let quad = [spline(2, vec![[0., 0., 0., 1.], [2., 1., 0.5, 1.], [5., 3., 1., 1.]])];
    let spatial = [spline(3, vec![[0., 0., 0., 1.], [2., 0., 0., 1.], [4., 2., 1., 1.], [6., 3., 0., 1.]])];
    let closed = [spline(5, vec![
        [0., 0., 0., 1.], [4., 0., 0., 1.], [6., 6., 2., 1.], [-4., 6., 4., 1.], [-4., 0., 0., 1.], [0., 0., 0., 1.],
    ])];
    let crosses_up = [spline(2, vec![[0., 0., 0., 1.], [2., 1., 0., 1.], [4., 0., 0., 1.]])];
    let curve_ring_gap = [spline(3, vec![[0., 0., 0., 1.], [2., 0., 0., 1.], [2., 2., 0., 1.], [5e-7, 0., 0., 1.]])];
    let gap = [line([-2., 0., 0.], O), line([1e-9, 0., 0.], [2., 0., 0.])];
    let apart = [line(O, [2., 0., 0.]), line([2.01, 0., 0.], [4., 0., 0.])];
    let kink = [line(O, [2., 0., 0.]), line([2., 0., 0.], [4., 1., 0.])];
    for (name, path, frame, cap) in [
        ("straight-follow", straight.as_slice(), follow, true),
        ("straight-translate", &straight, translate, false),
        ("straight-upright", &straight, SweepFrame::Upright(Z), true),
        ("straight-up-invalid", &straight, SweepFrame::Upright([f64::NAN, 0., 0.]), true),
        ("weak-straight", &weak, follow, true),
        ("arc-single", &open_arc, follow, true),
        ("arc-pair", &double_arc, follow, true),
        ("arc-closed", &full_arc, follow, true),
        ("mixed", &bent, follow, true),
        ("translate-spline", &quad, translate, true),
        ("translate-mixed", &bent, translate, true),
        ("translate-kink", &kink, translate, false),
        ("unproved-follow", &gap, follow, false),
        ("unproved-translate", &gap, translate, false),
        ("disjoint", &apart, follow, false),
        ("closure-gap", &curve_ring_gap, translate, false),
        ("follow-planar", &quad, follow, true),
        ("follow-spatial", &spatial, follow, true),
        ("follow-closed", &closed, follow, true),
        ("upright-spatial", &spatial, SweepFrame::Upright(Z), true),
        ("upright-arc", &open_arc, SweepFrame::Upright(Z), true),
        ("upright-start-parallel", &spatial, SweepFrame::Upright(X), false),
        ("upright-interior-parallel", &crosses_up, SweepFrame::Upright(X), false),
    ] {
        capture(name, &section, path, frame, cap);
    }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn arc(center: [f64; 3], axis: [f64; 3], reference: [f64; 3], radius: f64, start: f64, end: f64) -> Curve {
    Curve::Arc { center, axis, reference, radius, start, end }
}

fn spline(degree: usize, points: Vec<[f64; 4]>) -> Curve {
    let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
    Curve::Nurbs { degree, points, knots }
}

fn capture(name: &str, section: &[Curve], path: &[Curve], frame: SweepFrame, cap: bool) {
    use solidcore::curve::path::PathCheck;
    let data = match sweep_placed(section, path, frame, cap) {
        Ok((body, poses, route)) => {
            let (record, _) = body.to_record().unwrap();
            let kind = match route { SweepRoute::Line => 0., SweepRoute::Arc => 1., SweepRoute::Segments => 2., SweepRoute::Curve(_) => 3. };
            let mut data = vec![1., kind, record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
                body.area(1e-7).unwrap(), if cap { body.volume(1e-7).unwrap() } else { 0. }];
            let (lo, hi) = body.bounds().unwrap();
            data.extend(lo); data.extend(hi);
            for pose in poses { data.extend(pose.t); data.extend(pose.m.into_iter().flatten()); }
            data
        },
        Err(Error::Argument) => vec![0., 0.],
        Err(Error::PathUndecided { piece, check }) => vec![0., 1., piece as f64, match check {
            PathCheck::Gap => 0., PathCheck::Length => 1., PathCheck::Forward => 2., PathCheck::OffLine => 3.,
            PathCheck::Circle => 4., PathCheck::Reached => 5., PathCheck::Turn => 6., PathCheck::Open => 7.,
        }],
        Err(Error::PathGap { join }) => vec![0., 2., join as f64],
        Err(Error::Unsupported(_)) if name.ends_with("-parallel") => vec![0., 3.],
        Err(err) => panic!("placed sweep {name}: {err:?}"),
    };
    super::row(&format!("sweep-placed-{name}"), data);
}
