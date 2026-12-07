use solidcore::{
    curve::{arc::ArcDefinition, curve::Curve, ellipse::Ellipse, path::{self, PathPiece, PathShape, PathTolerances, Segment}},
    kernel::Kernel,
    math::{Point3, Transform, Vec3},
    nurbs::{b_spline_curve::BSplineCurve, crv_basic::Curve as NetCurve, math::{CPoint, NOW}},
    sweep::segments::{line_placements, sweep_along_segments, turn_placements},
};
use std::f64::consts::{FRAC_1_SQRT_2 as W, FRAC_PI_2 as Q, PI, TAU};

use super::sweep_path_queries::{doubt, line, verdict};

const TOL: PathTolerances = PathTolerances { gap: 1e-9, turn: 1e-12, length: 1e-12, closed: 1e-6 };

pub(super) fn run() {
    joins();
    segmented();
    profiles();
    placements();
}

fn row(name: &str, data: impl IntoIterator<Item = f64>) {
    super::row(&format!("sweep-profile-{name}"), data);
}

fn segment_values(segments: &[Segment]) -> Vec<f64> {
    let mut data = vec![1., segments.len() as f64];
    for segment in segments {
        let start = segment.start();
        data.extend([start.x, start.y, start.z, segment.length().unwrap()]);
    }
    data
}

fn joins() {
    let start = Point3::new(4., 0., 0.);
    let line = |start, end| Segment::Line { start, end };
    let first = line(Point3::ZERO, start);
    let arc = |axis, angle, z| Segment::Arc {
        start: start + Vec3::Z * z, centre: Point3::new(4., 2., 0.), axis, angle,
    };
    let quarter = arc(Vec3::Z, Q, 0.);
    let straight = line(start, Point3::new(8., 0., 0.));
    let apart = line(Point3::new(5., 0., 0.), Point3::new(9., 0., 0.));
    let leaving = line(Point3::new(6., 2., 0.), Point3::new(6., 3., 0.));
    for (name, pieces, tol) in [
        ("joins-tangent", vec![first, quarter], TOL),
        ("joins-three", vec![first, quarter, leaving], TOL),
        ("joins-elevated", vec![line(Vec3::Z * 3., start + Vec3::Z * 3.), arc(Vec3::Z * 5., Q, 3.)], TOL),
        ("joins-kink", vec![first, line(start, Point3::new(4., 4., 0.))], TOL),
        ("joins-apart", vec![first, apart], TOL),
        ("joins-gap-boundary", vec![first, apart], PathTolerances { gap: 1., ..TOL }),
        ("joins-turn-boundary", vec![first, straight], PathTolerances { turn: 0., ..TOL }),
        ("joins-length-boundary", vec![first], PathTolerances { length: 4., ..TOL }),
        ("joins-negative", vec![first, arc(Vec3::Z, -Q, 0.)], TOL),
        ("joins-zero-turn", vec![first, arc(Vec3::Z, 0., 0.)], TOL),
        ("joins-wide", vec![first, arc(Vec3::Z, TAU + 1e-6, 0.)], TOL),
        ("joins-axis-zero", vec![first, arc(Vec3::ZERO, Q, 0.)], TOL),
        ("joins-back", vec![first, arc(-Vec3::Z, Q, 0.)], TOL),
        ("joins-empty", vec![], TOL),
    ] {
        let data = match path::segments_join(&pieces, &tol) {
            PathShape::Is(()) => segment_values(&pieces),
            PathShape::Not => vec![2.],
            PathShape::Undecided(d) => doubt(d),
        };
        row(name, data);
    }
}

fn spline(high: f64, weight: f64) -> Curve {
    let rational = weight != NOW;
    let controls = vec![CPoint::new(0., 0., 0., if rational { 1. } else { NOW }),
        CPoint::new(2., 4., high, weight), CPoint::new(4., 0., 0., if rational { 1. } else { NOW })];
    Curve::from(BSplineCurve::from_nurb(NetCurve::new(controls, 2, vec![0., 0., 0., 1., 1., 1.]).unwrap(), 3, rational))
}

fn segmented() {
    let k = Kernel::default();
    let lead = PathPiece::of_curve(line([0.; 3], [4., 0., 0.]));
    let arc = |axis, start, end| PathPiece::of_arc(&k, &ArcDefinition {
        centre: Point3::new(4., 2., 0.), radius: 2., axis, reference: -Vec3::Y, start, end,
    }).unwrap();
    let corner = arc(Vec3::Z, 0., Q);
    let continuation = PathPiece::of_curve(line([6., 2., 0.], [6., 3., 0.]));
    for (name, pieces, tol) in [
        ("segments-open", vec![lead.clone(), corner.clone()], TOL),
        ("segments-three", vec![lead.clone(), corner.clone(), continuation], TOL),
        ("segments-back", vec![lead.clone(), arc(-Vec3::Z, 0., Q)], TOL),
        ("segments-closed", vec![arc(Vec3::Z, 0., PI), arc(Vec3::Z, PI, TAU)], TOL),
        ("segments-single", vec![lead.clone()], TOL),
        ("segments-open-boundary", vec![lead.clone(), corner.clone()], PathTolerances { closed: 40_f64.sqrt(), ..TOL }),
        ("segments-too-near", vec![lead.clone(), corner.clone()], PathTolerances { closed: 7., ..TOL }),
        ("segments-turn-boundary", vec![lead.clone(), corner], PathTolerances { turn: 0., ..TOL }),
        ("segments-unsupported", vec![lead, PathPiece::of_curve(spline(0., NOW))], TOL),
    ] {
        let data = match path::path_as_segments(&k, &pieces, &tol).unwrap() {
            PathShape::Is(segments) => segment_values(&segments),
            PathShape::Not => vec![2.],
            PathShape::Undecided(d) => doubt(d),
        };
        row(name, data);
    }
}

fn profiles() {
    let k = Kernel::default();
    let square = |height| {
        let p = [[0.; 3], [2., 0., 0.], [2., 2., height], [0., 2., 0.]];
        (0..4).map(|i| line(p[i], p[(i + 1) % 4])).collect::<Vec<_>>()
    };
    let flat = square(0.);
    let warped = square(1e-8);
    let circle = PathPiece::of_arc(&k, &ArcDefinition {
        centre: Point3::new(1., 2., 3.), radius: 2., axis: Vec3::X, reference: Vec3::Y, start: 0., end: TAU,
    }).unwrap();
    let circle = circle.curve();
    let almost = [flat[0].clone(), flat[1].clone(), flat[2].clone(), line([0., 2., 0.], [0.125, 0., 0.])];
    for (name, profile, gap) in [
        ("loop-square", flat.as_slice(), 1e-9), ("loop-open", &flat[..3], 1e-9),
        ("loop-circle", std::slice::from_ref(circle), 1e-9), ("loop-gap-boundary", &almost, 0.125),
        ("loop-empty", &[], 1e-9),
    ] {
        row(name, [verdict(path::closed_loop(&k, profile, gap).unwrap())]);
    }

    let rational = spline(0., W);
    let signed = spline(0., -0.25);
    let nonplanar = spline(1e-3, NOW);
    for (name, profile, normal, ratio) in [
        ("plane-square", flat.as_slice(), Vec3::Z, 1e-9), ("plane-edge-on", flat.as_slice(), Vec3::X, 1e-9),
        ("plane-warped-loose", warped.as_slice(), Vec3::Z, 1e-8), ("plane-warped-tight", warped.as_slice(), Vec3::Z, 1e-10),
        ("plane-circle", std::slice::from_ref(circle), Vec3::X, 1e-9), ("plane-rational", std::slice::from_ref(&rational), Vec3::Z, 1e-9),
        ("plane-signed", std::slice::from_ref(&signed), Vec3::Z, 1e-9), ("plane-control-outside", std::slice::from_ref(&nonplanar), Vec3::Z, 1e-4),
        ("plane-empty", &[], Vec3::Z, 1e-9),
    ] {
        row(name, [verdict(path::profile_square_to(profile, normal, ratio).unwrap())]);
    }
    for (name, profile, point, ratio) in [
        ("slab-above", flat.as_slice(), Point3::new(1., 1., 3.), 1e-9),
        ("slab-close", flat.as_slice(), Point3::new(1., 1., 1e-9), 1e-9),
        ("slab-outside-footprint", flat.as_slice(), Point3::new(5., 7., 0.), 1e-9),
        ("slab-warped-retained", warped.as_slice(), Point3::new(1., 1., 1e-9), 1e-9),
        ("slab-warped-away", warped.as_slice(), Point3::new(1., 1., 1e-3), 1e-9),
        ("slab-circle", std::slice::from_ref(circle), Point3::new(1.5, 2., 3.), 1e-9),
        ("slab-rational", std::slice::from_ref(&rational), Point3::new(2., 2., 3.), 1e-9),
        ("slab-linear", &flat[..1], Point3::new(1., 1., 3.), 1e-9),
    ] {
        row(name, [path::point_off_plane_of(&k, profile, point, ratio).map_or(3., verdict)]);
    }
}

fn placements() {
    capture_placements("placement-line", Some(line_placements(Vec3::new(0., 0.6, 0.8), 10.)));
    capture_placements("placement-turn", turn_placements(Point3::X, Vec3::Z * 3., 180.).ok());
    capture_placements("placement-oblique", turn_placements(Point3::new(1., -2., 3.), Vec3::new(1., 2., 2.), 90.).ok());
    capture_placements("placement-axis-zero", turn_placements(Point3::ZERO, Vec3::ZERO, 90.).ok());

    let mut k = Kernel::default();
    let disc = ArcDefinition { centre: Point3::ZERO, axis: Vec3::X, reference: Vec3::Y, radius: 0.5, start: 0., end: TAU };
    let profile = [Curve::from(Ellipse::arc(&k, &disc).unwrap())];
    for (name, distance, angle, extend, cap) in [
        ("placement-mixed-before", 4., Q, false, true),
        ("placement-mixed-inside", 1., Q, false, true),
        ("placement-mixed-three", 4., Q, true, false),
        ("placement-mixed-backwards", 4., -Q, false, true),
    ] {
        let joint = Point3::new(distance, 0., 0.);
        let mut segments = vec![Segment::Line { start: Point3::ZERO, end: joint },
            Segment::Arc { start: joint, centre: Point3::new(distance, 2., 0.), axis: Vec3::Z, angle }];
        if extend {
            segments.push(Segment::Line { start: Point3::new(distance + 2., 2., 0.), end: Point3::new(distance + 2., 3., 0.) });
        }
        let placed = sweep_along_segments(&mut k, &profile, &segments, cap, &TOL)
            .ok().map(|(_, placed)| placed);
        capture_placements(name, placed);
    }
}

fn capture_placements(name: &str, placements: Option<[Transform; 3]>) {
    let Some(stations) = placements else { row(name, [0.]); return; };
    let mut data = vec![1.];
    for t in stations {
        for v in [t.transform_point(Point3::ZERO), t.transform_vector(Vec3::X), t.transform_vector(Vec3::Y), t.transform_vector(Vec3::Z)] {
            data.extend([v.x, v.y, v.z]);
        }
    }
    row(name, data);
}
