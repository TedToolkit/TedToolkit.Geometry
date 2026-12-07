use std::error::Error;

use solidcore::nurbs::basis_adv::{basis_derivs_array, compatible_knot_array_mult, increase_knot_mult, insert_knots};
use solidcore::nurbs::basis_basic::basis_derivs;
use solidcore::nurbs::knots::{KnotVector, Side};

use super::portable_sweep_faces::print_row;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let knots = [0., 0., 0., 0., 0.3, 0.5, 0.5, 0.7, 1., 1., 1., 1.];
    let basis = KnotVector::from_slice(&knots)?;
    let sites = [0., 0.1, 0.3, 0.42, 0.5, 0.6, 0.99, 1.];
    for (name, side) in [("left", Side::Right), ("right", Side::Left)] {
        let array = basis_derivs_array(&basis, 3, &sites, side, 4)?;
        let mut rows = Vec::new();
        for (j, &t) in sites.iter().enumerate() {
            let single = basis_derivs(&basis, 3, t, side, 4)?;
            assert_eq!(single.span, array.spans[j]);
            rows.push((single.span - 3) as f64);
            for (k, single_row) in single.derivs.iter().enumerate() {
                for (i, &value) in single_row.iter().enumerate() {
                    let observed = array.derivs[k][i][j];
                    assert!((observed - value).abs() <= 1e-10 * value.abs().max(1.));
                    rows.push(observed);
                }
            }
        }
        print_row(&format!("basis-batch-{name}"), rows);
    }

    let mut first = [0., 0., 0., 0.3, 0.5, 0.5, 1., 1., 1.];
    let mut second = [0., 0., 0., 0.2, 0.5, 0.7, 0.7, 1., 1., 1.];
    let (a, b) = compatible_knot_array_mult(&mut first, &mut second, 2)?;
    print_row("basis-plan-first", a);
    print_row("basis-plan-second", b);

    let mut long = [0., 0., 1., 2., 2.];
    let mut short = [0., 0., 0.25, 1., 1.];
    let (a, b) = compatible_knot_array_mult(&mut long, &mut short, 1)?;
    print_row("basis-plan-rescaled", short.into_iter().chain(a).chain(b));

    let mut near = [0., 0., 0., 0.5, 1., 1., 1.];
    let mut double = [0., 0., 0., 0.5 + 5e-13, 0.5 + 5e-13, 1., 1., 1.];
    let (a, b) = compatible_knot_array_mult(&mut near, &mut double, 2)?;
    assert!(b.is_empty());
    print_row("basis-plan-near", a);

    let quadratic = [0., 0., 0., 0.5, 1., 1., 1.];
    print_row("basis-merge", insert_knots(&quadratic, 2, &[0.25, 0.5, 0.75])?);
    let cubic = [0., 0., 0., 0., 0.3, 0.5, 0.5, 1., 1., 1., 1.];
    print_row("basis-increase", increase_knot_mult(&cubic, 3, 1)?);
    print_row("basis-advanced-refusals", [
        insert_knots(&quadratic, 2, &[0., 0.5]).is_err(),
        insert_knots(&quadratic, 2, &[0.5, 1.]).is_err(),
        increase_knot_mult(&cubic, 3, 2).is_err(),
    ].map(|value| u8::from(value) as f64));
    Ok(())
}
