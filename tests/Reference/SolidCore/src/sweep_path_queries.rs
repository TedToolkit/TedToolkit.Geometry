use solidcore::{
    curve::{arc::{self, ArcDefinition, Join}, curve::Curve, line::Line,
        path::{self, PathCheck, PathDoubt, PathPiece, PathShape, PathTolerances}},
    geom::certified::Verdict,
    kernel::Kernel,
    math::{Point3, Vec3},
};
use std::f64::consts::{FRAC_PI_2 as Q, PI, TAU};

const TOL: PathTolerances = PathTolerances { gap: 1e-9, turn: 1e-12, length: 1e-12, closed: 1e-6 };

pub(super) fn run() {
    projected_arcs();
    straight_paths();
    round_paths();
}

fn xyz(p: Vec3) -> [f64; 3] { [p.x, p.y, p.z] }

pub(super) fn verdict(v: Verdict) -> f64 {
    match v { Verdict::Undecided => 0., Verdict::Yes => 1., Verdict::No => 2. }
}

fn projected_arcs() {
    let c = Point3::new(1., 2., 3.);
    let start = Point3::new(5., 2., 6.);
    let end = Point3::new(1., 11., -2.);
    for (name, axis, a, b) in [
        ("project-quarter", Vec3::Z * 5., start, end),
        ("project-reversed", -Vec3::Z, start, end),
        ("project-full", Vec3::Z, start, Point3::new(2., 2., -2.)),
        ("project-small-angle", Vec3::Z, start, Point3::new(2., 2. + 5e-10, 3.)),
        ("project-oblique", Vec3::new(1., 2., 3.), start, end),
        ("project-start-axis", Vec3::Z, c + Vec3::Z, end),
        ("project-end-axis", Vec3::Z, start, c + Vec3::Z),
        ("project-zero-axis", Vec3::ZERO, start, end),
    ] {
        let row = match ArcDefinition::from_points(c, axis, a, b) {
            Ok(arc) => arc_values(&arc),
            Err(_) => vec![0.],
        };
        super::row(&format!("sweep-path-{name}"), row);
    }
}

fn arc_values(arc: &ArcDefinition) -> Vec<f64> {
    let mut values = vec![1., arc.radius, arc.start, arc.end];
    for t in [arc.start, 0.5 * (arc.start + arc.end), arc.end] { values.extend(xyz(arc.point_at(t).unwrap())); }
    values.push(arc.angle_of(Point3::new(1., -5., 1.)).unwrap());
    values
}

pub(super) fn line(a: [f64; 3], b: [f64; 3]) -> Curve {
    Curve::from(Line::create_line_segment(3, Point3::from_array(a), Point3::from_array(b), None).unwrap())
}

pub(super) fn doubt(d: PathDoubt) -> Vec<f64> {
    let check = match d.check {
        PathCheck::Gap => 0., PathCheck::Length => 1., PathCheck::Forward => 2.,
        PathCheck::OffLine => 3., PathCheck::Circle => 4., PathCheck::Reached => 5.,
        PathCheck::Turn => 6., PathCheck::Open => 7.,
    };
    vec![0., d.piece as f64, check]
}

fn straight_paths() {
    let k = Kernel::default();
    let a = [0.; 3];
    let b = [3., 4., 0.];
    let c = [6., 8., 0.];
    let d = [9., 12., 0.];
    for (name, lines, gap, length) in [
        ("straight-single", vec![line(a, b)], TOL.gap, TOL.length),
        ("straight-chain", vec![line(a, b), line(b, c)], TOL.gap, TOL.length),
        ("straight-back", vec![line(a, b), line(b, c), line(c, b)], TOL.gap, TOL.length),
        ("straight-bent", vec![line(a, b), line(b, c), line(c, [9., 12., 0.005])], TOL.gap, TOL.length),
        ("straight-bent-loose", vec![line(a, b), line(b, c), line(c, [9., 12., 0.005])], 0.01, TOL.length),
        ("straight-apart", vec![line(a, b), line([3., 4., 1e-6], c)], TOL.gap, TOL.length),
        ("straight-gap-boundary", vec![line(b, c), line([7., 8., 0.], [10., 12., 0.])], 1., TOL.length),
        ("straight-length-boundary", vec![line(a, b)], TOL.gap, 5.),
        ("straight-short", vec![line(a, b)], TOL.gap, 5.5),
        ("straight-off-line-boundary", vec![line(a, [1., 1e-9, 0.]), line([1., 1e-9, 0.], [2., 0., 0.])], TOL.gap, TOL.length),
        ("straight-empty", vec![], TOL.gap, TOL.length),
    ] {
        let refs = lines.iter().collect::<Vec<_>>();
        let row = match path::path_as_line(&k, &refs, &PathTolerances { gap, length, ..TOL }).unwrap() {
            PathShape::Is(p) => vec![1., p.direction.x, p.direction.y, p.direction.z, p.length],
            PathShape::Not => vec![2.],
            PathShape::Undecided(d) => doubt(d),
        };
        super::row(&format!("sweep-path-{name}"), row);
    }
    for (name, from, tol) in [("inside", b, 1e-9), ("outside", c, 1e-9), ("boundary", c, 5.)] {
        let row = arc::curves_meet(&k, &line(a, b), &line(from, d), tol).unwrap();
        super::row(&format!("sweep-path-meets-{name}"), [verdict(row)]);
    }
}

fn round_paths() {
    let k = Kernel::default();
    let def = |start, end| ArcDefinition { centre: Point3::ZERO, axis: Vec3::Z, reference: Vec3::X, radius: 2., start, end };
    let first = def(0., Q);
    let shifted = ArcDefinition { reference: Vec3::Y, ..first };
    let flipped = ArcDefinition { axis: -Vec3::Z, ..first };
    let raised = ArcDefinition { centre: Point3::new(0., 0., 1e-5), ..shifted };
    let larger = ArcDefinition { radius: 2.125, ..first };
    let tilted = ArcDefinition { axis: Vec3::new(1e-6, 0., 1.), ..shifted };
    for (name, other, gap) in [
        ("same", first, TOL.gap), ("shifted", shifted, TOL.gap), ("flipped", flipped, TOL.gap),
        ("raised", raised, TOL.gap), ("larger", larger, 0.125), ("tilted", tilted, TOL.gap),
        ("undecided", first, 1e-15),
    ] {
        let on = arc::arcs_on_one_circle(&first, &other, gap).unwrap();
        super::row(&format!("sweep-path-agreement-{name}"), [verdict(on.circle), verdict(on.frame)]);
    }
    for (name, point, uncertainty, tolerance) in [
        ("inside", Point3::new(2., 0., 0.), 0., 1e-9),
        ("uncertain", Point3::new(2., 0., 0.), 1e-6, 1e-6),
        ("outside", Point3::new(2., 0., 1e-3), 0., 1e-9),
    ] {
        let result = arc::at_angle(&first, 0., uncertainty, point, tolerance).unwrap();
        super::row(&format!("sweep-path-angle-{name}"), [verdict(result)]);
    }

    let pieces = |arcs: &[ArcDefinition]| arcs.iter().map(|a| PathPiece::of_arc(&k, a).unwrap()).collect::<Vec<_>>();
    let largest = def(Q, 3. * Q);
    let ring = [first, largest, def(3. * Q, TAU)];
    let quarters = [first, shifted, def(PI, 3. * Q), def(3. * Q, TAU)];
    let full = def(0., TAU);
    let gapped = def(Q + 0.001, PI);
    for (name, defs, gap) in [
        ("circular-open", vec![first, largest], TOL.gap),
        ("circular-reframed", vec![first, shifted], TOL.gap),
        ("circular-full", ring.to_vec(), TOL.gap),
        ("circular-twice", vec![full, full], TOL.gap),
        ("circular-raised", vec![first, raised], TOL.gap),
        ("circular-tilted", vec![first, tilted], TOL.gap),
        ("circular-gap", vec![first, gapped], TOL.gap),
        ("circular-boundary", vec![first], 1e-15),
        ("circular-empty", vec![], TOL.gap),
    ] {
        let row = match path::path_as_arc(&k, &pieces(&defs), &PathTolerances { gap, ..TOL }).unwrap() {
            PathShape::Is(p) => {
                let mut row = vec![1., p.angle];
                row.extend(xyz(p.centre)); row.extend(xyz(p.axis)); row
            },
            PathShape::Not => vec![2.],
            PathShape::Undecided(d) => doubt(d),
        };
        super::row(&format!("sweep-path-{name}"), row);
    }
    for (name, defs, mode, gap) in [
        ("join-open", vec![first, shifted], Join::Open, TOL.gap),
        ("join-frame", ring.to_vec(), Join::ClosedAtFrameStart, TOL.gap),
        ("join-longest", ring.to_vec(), Join::ClosedAtMiddleOfLongest, TOL.gap),
        ("join-tie", quarters.to_vec(), Join::ClosedAtMiddleOfLongest, TOL.gap),
        ("join-twice", vec![full, full], Join::ClosedAtFrameStart, TOL.gap),
        ("join-raised", vec![first, raised], Join::Open, TOL.gap),
        ("join-gap", vec![first, gapped], Join::Open, TOL.gap),
        ("join-wrong-closure", vec![first, shifted], Join::ClosedAtFrameStart, TOL.gap),
        ("join-undecided", vec![first], Join::Open, 1e-15),
        ("join-empty", vec![], Join::Open, TOL.gap),
    ] {
        let row = match arc::join_arcs(&k, &pieces(&defs), mode, gap) {
            Ok((joined, _)) => arc_values(&joined),
            Err(_) => vec![0.],
        };
        super::row(&format!("sweep-path-{name}"), row);
    }
}
