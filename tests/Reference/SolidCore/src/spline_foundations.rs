use std::error::Error;

use solidcore::math::Transform;
use solidcore::nurbs::basis_basic::{basis_derivs, find_all_span_maxima, find_global_max};
use solidcore::nurbs::knots::{KnotVector, Side};
use solidcore::Vec3;

use super::{portable_sweep_faces::print_row, standalone_spline_construction::spline};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (key, degree, index, knots) in [
        ("linear", 1, 1, &[0., 0., 0.3, 1., 1.][..]),
        ("asymmetric", 3, 2, &[0., 0., 0., 0., 0.23, 0.61, 1., 1., 1., 1.][..]),
        ("multiple", 3, 3, &[0., 0., 0., 0., 0.4, 0.4, 0.4, 1., 1., 1., 1.][..]),
    ] {
        let basis = KnotVector::from_slice(knots)?;
        let (max, u) = find_global_max(&basis, index, degree, 1e-5)?;
        let spans = find_all_span_maxima(&basis, index, degree, 1e-5)?;
        print_row(&format!("basis-extrema-{key}"), [max, u].into_iter().chain(spans.min).chain(spans.max));
    }
    let knots = [0., 0., 0., 0., 0.4, 0.4, 0.4, 1., 1., 1., 1.];
    let basis = KnotVector::from_slice(&knots)?;
    // SolidCore names the interval boundary: its Left starts the span at the knot.
    for (key, t, side) in [("start", 0., Side::Left), ("left", 0.4, Side::Right),
        ("right", 0.4, Side::Left), ("end", 1., Side::Right)] {
        let row = basis_derivs(&basis, 3, t, side, 1)?;
        print_row(&format!("basis-jet-{key}"), [row.span as f64 - 3.].into_iter().chain(row.derivs.into_iter().flatten()));
    }

    let points = [[1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
    let knots = [0., 0., 0., 1., 1., 1.];
    let transform = Transform::from_axes(Vec3::new(2., 0., 0.), Vec3::new(0., 3., 0.), Vec3::Z, Vec3::new(1., 1., 1.));
    for (key, weights) in [("rational", &[1., std::f64::consts::FRAC_1_SQRT_2, 1.][..]), ("polynomial", &[][..])] {
        let curve = spline(2, &points, &knots, weights)?;
        let (image, bound) = curve.affine_image(&transform)?;
        let mut row = vec![bound];
        for i in 0..=16 {
            let p = image.evaluate_point(f64::from(i) / 16.)?;
            row.extend([p.x, p.y, p.z]);
        }
        print_row(&format!("affine-spline-{key}"), row);
    }
    let mut curve = spline(2, &points, &knots, &[1., 0.5, 1.])?;
    let singular = Transform::from_axes(Vec3::X, Vec3::Y, Vec3::ZERO, Vec3::ZERO);
    let singular_refused = curve.affine_image(&singular).is_err();
    curve.get_or_create_gw_nurb()?.cpts_mut()[1].w = -0.5;
    let negative_refused = curve.affine_image(&Transform::IDENTITY).is_err();
    curve.get_or_create_gw_nurb()?.cpts_mut()[1].w = 0.;
    let zero_refused = curve.affine_image(&Transform::IDENTITY).is_err();
    print_row("affine-spline-refusals", [singular_refused, negative_refused, zero_refused].map(|v| u8::from(v) as f64));
    Ok(())
}
