use solidcore::{Vec3, curve::{arc::ArcDefinition, arc_of::arc_of_circle}, eval::Frame,
    geom::certified::{self, Bounded, Verdict}};

pub(super) fn run() {
    let mut row = Vec::new();
    for (value, bound, tolerance) in [
        (1., 0., 1.), (1., 1e-17, 1.), (1., 1e-17, 1. + f64::EPSILON), (1., 1e-17, 1. - f64::EPSILON),
        (1., 0.1, 1.2), (1., 0.1, 0.8), (1., 0.1, 1.05), (1., -5., 0.5), (1., f64::NAN, 0.5),
        (f64::NAN, 0., 1.), (f64::INFINITY, 0., 1.), (1., 0., f64::NAN),
    ] {
        let value = Bounded { value, bound };
        row.extend([verdict(value.at_most(tolerance)), verdict(value.above(tolerance))]);
    }
    for first in [Verdict::Undecided, Verdict::Yes, Verdict::No] {
        for second in [Verdict::Undecided, Verdict::Yes, Verdict::No] {
            row.push(verdict(first.and(second)));
        }
    }
    super::row("certified-verdicts", row);

    let mut row = Vec::new();
    for point in [Vec3::new(3., 4., 0.), Vec3::new(1e-170, 0., 0.), Vec3::new(1e-160, 1e-160, 0.), Vec3::ZERO] {
        let distance = certified::distance(point, Vec3::ZERO);
        row.extend([distance.value, distance.bound, verdict(distance.above(0.))]);
    }
    super::row("certified-distance", row);

    let a = Vec3::X;
    let b = Vec3::new(0.5, 0.75_f64.sqrt(), 0.);
    let mut row = Vec::new();
    for (first_error, second_error) in [(0., 0.), (1e-12, 2e-12)] {
        for bounded in [certified::dot(a, b, first_error, second_error),
            certified::one_minus_dot(a, b, first_error, second_error), certified::cross_length(a, b, first_error, second_error)] {
            row.extend([bounded.value, bounded.bound]);
        }
    }
    for bounded in [certified::difference(5., 1.), certified::scaled(Bounded { value: -2., bound: 0.1 }, 3.),
        certified::scaled(Bounded { value: 1e-200, bound: 0. }, 1e-200)] {
        row.extend([bounded.value, bounded.bound]);
    }
    row.extend([certified::unit_error(), certified::unit_error_of(1e-12, 5.)]);
    let unit = certified::unit(Vec3::new(3., 4., 0.)).unwrap();
    assert!(certified::unit(Vec3::new(1e-13, 0., 0.)).is_none());
    assert!(certified::unit(Vec3::new(f64::NAN, 0., 1.)).is_none());
    row.extend([unit.x, unit.y, unit.z]);
    super::row("certified-vector-operations", row);

    let tau = std::f64::consts::TAU;
    for (name, x, y, r, interval) in [
        ("partial", Vec3::Y, Vec3::Z, 5., [0.25, 2.]), ("full", Vec3::Y, Vec3::Z, 5., [0., tau]),
        ("small", Vec3::X, Vec3::Y, 1e-9, [0., 1e-9]),
        ("near-frame", Vec3::X * (1. + 8e-15), Vec3::new(8e-15, 1., 0.), 1e6, [0., 2.]),
        ("skew", Vec3::X, Vec3::new(5e-10, 1., 0.), 1e6, [0., 2.]),
        ("nonunit", Vec3::X * 2., Vec3::Y, 1., [0., 1.]), ("parallel", Vec3::X, Vec3::X, 1., [0., 1.]),
        ("large-sweep", Vec3::X, Vec3::Y, 1., [0., tau + 1e-9]), ("reversed", Vec3::X, Vec3::Y, 1., [1., 0.]),
        ("zero-sweep", Vec3::X, Vec3::Y, 1., [1., 1.]), ("zero-radius", Vec3::X, Vec3::Y, 0., [0., 1.]),
        ("invalid", Vec3::X, Vec3::Y, f64::NAN, [0., 1.]),
    ] {
        let frame = Frame { origin: [1., 2., 3.], x_axis: [x.x, x.y, x.z], y_axis: [y.x, y.y, y.z] };
        record(&format!("certified-arc-{name}"), arc_of_circle(&frame, r, interval).ok());
    }

    for (name, axis, reference) in [("valid", Vec3::Y * 3., Vec3::Z * 5.),
        ("almost", Vec3::Z, Vec3::new(1., 0., 0.5e-9)), ("oblique", Vec3::Z, Vec3::new(1., 0., 2e-9)),
        ("collapsed", Vec3::ZERO, Vec3::X)] {
        let arc = ArcDefinition { centre: Vec3::new(1., 2., 3.), axis, reference, radius: 5., start: -0.25, end: 1.5 };
        record(&format!("certified-axis-{name}"), arc.placement().ok().map(|_| arc));
    }
}

fn record(name: &str, arc: Option<ArcDefinition>) {
    let Some(arc) = arc else { super::row(name, [0.]); return; };
    let frame = arc.placement().unwrap();
    let x = frame.x_axis();
    let z = frame.z_axis();
    let mut row = vec![1., arc.radius, arc.start, arc.end, x.x, x.y, x.z, z.x, z.y, z.z];
    for (angle, error) in [(arc.start, 0.), ((arc.start + arc.end) * 0.5, 2e-9), (arc.end, 1e-12)] {
        let (point, bound) = arc.point_at_bounded(angle, error).unwrap();
        row.extend([point.x, point.y, point.z, bound]);
    }
    super::row(name, row);
}

fn verdict(value: Verdict) -> f64 {
    match value { Verdict::Undecided => 0., Verdict::Yes => 1., Verdict::No => 2. }
}
