use solidcore::eval::Curve2;

use super::row;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let broken = Curve2::Spline {
        knots: vec![0., 0., 0.5, 0.5, 1., 1.],
        points: vec![[0., 0.], [1., 2.], [5., -1.], [6., 3.]],
    };
    let rational = Curve2::RationalSpline {
        knots: vec![-2., -2., -2., 3., 3., 3.],
        homogeneous: vec![[1., 2., 1.], [1.5, -2., -0.2], [2., -3., 1.]],
    };
    let singular = Curve2::RationalSpline {
        knots: vec![0., 0., 2., 2.],
        homogeneous: vec![[1., 2., 1.], [2., -1., -1.]],
    };
    let unclamped = Curve2::Spline {
        knots: vec![-1., 0., 0., 1., 2., 2., 3.],
        points: vec![[0., 0.], [1., 2.], [2., -1.], [6., 3.]],
    };
    let malformed = Curve2::Spline {
        knots: vec![0., 1., 2., 3., 4., 5.],
        points: vec![[1., 0.], [2., 2.]],
    };
    for (key, curve, parameters) in [
        ("broken-polynomial", broken, &[-0.125, 0., 0.25, 0.5, 0.75, 1., 1.125, f64::NAN][..]),
        ("rational", rational, &[-2., -1., 0.5, 2., 3., 4.]),
        ("singular-weight", singular, &[0., 0.75, 1., 1.25, 2., f64::INFINITY]),
        ("unclamped", unclamped, &[-1.125, -1., 0., 0.5, 1., 1.5, 2., 3., 3.125]),
    ] {
        let mut values = curve.interval().ok_or("active chart interval")?.to_vec();
        for &t in parameters {
            values.extend(match curve.eval(t) {
                Some([x, y]) => [1., x, y],
                None => [0.; 3],
            });
        }
        row(key, values);
    }
    row("malformed", vec![f64::from(malformed.eval(2.).is_some())]);
    Ok(())
}
