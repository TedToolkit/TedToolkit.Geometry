use solidcore::eval::{Curve2, EvalSurface, collapse::{partial_bound, pcurve_onto_knots}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let flat = surface(1, vec![[0., 0., 0., 1.], [1., 0., 0., 1.], [0., 1., 0., 1.], [1., 1., 0., 1.]]);
    let quadratic = surface(2, (0..3).flat_map(|j| (0..3).map(move |i|
        [if i == 2 { 1. } else { 0. }, if j == 2 { 1. } else { 0. }, (i * j) as f64 / 4., 1.])).collect());
    print!("strip-bounds");
    for (axis, across, beyond, beyond_across) in [(0, [0.2, 0.2], 0., 0.), (0, [0.2, 0.8], 0., 0.),
        (1, [0.95, 1.], 0.04, 0.1), (0, [0., 1. + 1e-12], 0.05, 0.02)] {
        print!("\t{:.17e}", partial_bound(&quadratic, axis, across, beyond, beyond_across)?);
    }
    println!();
    let corner = Curve2::Spline {
        knots: vec![0., 0., 1., 1.],
        points: vec![[-1e-6, -1e-6], [0.5, 0.5]],
    };
    let corrected = pcurve_onto_knots(&flat, &corner, 1e-3)?.ok_or("The corner must be moved")?;
    println!("corner-repair\t{:.17e}\t{}\t{}", corrected.displacement,
        u8::from(pcurve_onto_knots(&flat, &corner, 1e-6).is_err()),
        u8::from(pcurve_onto_knots(&flat, &corrected.pcurve, 1e-3)?.is_none()));
    let positive_weights = Curve2::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[-0.5e-4, -1e-4, 0.5], [0.36, 0.24, 1.2], [1.2, 1.6, 2.]],
    };
    let corrected = pcurve_onto_knots(&quadratic, &positive_weights, 1e-2)?.ok_or("The rational trim must be moved")?;
    print!("rational-pcurve\t{:.17e}", corrected.displacement);
    if let Curve2::RationalSpline { homogeneous, .. } = corrected.pcurve {
        for control in homogeneous {
            for x in control {
                print!("\t{x:.17e}");
            }
        }
    }
    println!();

    let overflow = surface(1, vec![[1., 1., 1., 1e-310], [2., 1., 1., 1e-310],
        [1., 2., 1., 1e-310], [2., 2., 1., 1e-310]]);
    let varying = surface(1, vec![[0., 0., 0., 1.], [1., 0., 0., 1.], [0., 1., 0., 1.], [2., 2., 0., 2.]]);
    println!("refusals\t{}\t{}\t{}\t{}",
        u8::from(partial_bound(&overflow, 0, [0., 1.], 0., 0.).is_err()),
        u8::from(partial_bound(&overflow, 0, [0., 0.], 0., 0.).is_err()),
        u8::from(partial_bound(&varying, 0, [0., 1.], 0., 0.).is_err()),
        u8::from(partial_bound(&flat, 0, [1.1, 1.2], 0., 0.).is_err()));
    Ok(())
}

fn surface(degree: usize, ctrl: Vec<[f64; 4]>) -> EvalSurface {
    let count = degree + 1;
    let knots = [vec![0.; count], vec![1.; count]].concat();
    EvalSurface::nurbs([degree; 2], [knots.clone(), knots], [count; 2], ctrl)
}
