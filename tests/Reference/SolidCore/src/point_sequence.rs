use solidcore::{Vec3, geom::{geom_utility::p1::{triangle_area_squared, triangle_decomposition}, point_set::PointSequence}};

pub(super) fn run() {
    let square = [Vec3::ZERO, Vec3::new(2., 0., 0.), Vec3::new(2., 2., 0.), Vec3::new(0., 2., 0.)];
    let xy = [Vec3::new(1., 1., 0.), Vec3::new(3., 1., 0.), Vec3::new(1., 0., 0.), Vec3::new(2., 2., 0.),
        Vec3::new(1., 0.05, 0.), Vec3::new(1., 1., 0.1)];
    capture("square", &square, true, 1e-9, Some(Vec3::Z * 3.), &xy);
    capture("open", &square, false, 1e-9, None, &xy);
    capture("negative", &square, true, -0.1, None, &xy);
    capture("reversed", &square.into_iter().rev().collect::<Vec<_>>(), true, 1e-9, Some(Vec3::Z), &xy);
    capture("closed-repeat", &[&square[..], &square[..1]].concat(), true, 1e-9, Some(Vec3::Z), &xy);
    capture("twice", &[square, square].concat(), true, 1e-9, Some(Vec3::Z), &xy);
    capture("crossed", &[square[0], square[2], square[3], square[1]], true, 1e-9, Some(Vec3::Z), &xy);

    let tilted = [Vec3::new(0., 0., 1.), Vec3::new(2., 0., 2.), Vec3::new(2., 2., 3.), Vec3::new(0., 2., 2.)];
    capture("tilted", &tilted, true, 0.05, Some(Vec3::new(-1., -1., 2.)), &[
        Vec3::new(1., 1., 2.), Vec3::new(1., -0.04, 1.5), Vec3::new(1., -0.1, 1.5),
        Vec3::new(1., 1., 2.4), Vec3::new(1., 1., 3.1),
    ]);
    capture("empty", &[], true, 1e-9, None, &[Vec3::ZERO]);
    capture("point", &[Vec3::X], true, 0.05, None, &[Vec3::X, Vec3::new(1.03, 0., 0.), Vec3::ZERO]);
    capture("line", &[Vec3::ZERO, Vec3::X, Vec3::X * 2.], true, 0.05, None,
        &[Vec3::new(0.5, 0., 0.), Vec3::new(0.5, 0.04, 0.), Vec3::new(0.5, 0.06, 0.)]);

    let mut row = Vec::new();
    for (base, left, right) in [(2., 5.0_f64.sqrt(), 5.0_f64.sqrt()), (3., 4., 5.), (3., 5., 4.),
        (3., 5.0_f64.sqrt(), 20.0_f64.sqrt()), (3., 20.0_f64.sqrt(), 5.0_f64.sqrt()),
        (0., 1., 1.), (4., 1., 1.), (2., 1., 1.), (1., 4., 1.)] {
        match triangle_decomposition(base, left, right) {
            Ok((x, y)) => row.extend([1., x, y]),
            Err(_) => row.extend([0., 0., 0.]),
        }
    }
    super::row("triangle-decomposition", row);
    super::row("triangle-area-squared", [
        triangle_area_squared(Vec3::ZERO, Vec3::X * 2., Vec3::Y * 2.),
        triangle_area_squared(Vec3::new(7., 3., -5.), Vec3::new(8., 3., -4.), Vec3::new(7., 5., -4.)),
        triangle_area_squared(Vec3::X * 6., Vec3::X * 2., Vec3::X * 3.),
        triangle_area_squared(Vec3::X, Vec3::Y, Vec3::Z),
    ]);
}

fn capture(name: &str, points: &[Vec3], closed: bool, tolerance: f64, mut normal: Option<Vec3>, tests: &[Vec3]) {
    let mut sequence = PointSequence::new(points.to_vec(), tolerance, closed, normal.as_mut());
    let mut row = vec![f64::from(sequence.is_closed()), sequence.area().unwrap()];
    row.extend(tests.iter().map(|&point| f64::from(sequence.point_containment(point).unwrap().code())));
    super::row(&format!("point-sequence-{name}"), row);
}
