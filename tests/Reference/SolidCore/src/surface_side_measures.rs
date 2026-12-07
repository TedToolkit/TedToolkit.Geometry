use solidcore::{
    Kernel, Result,
    geom::extent2d::Extent2d,
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{side::{BoxSide, Bracket}, surface::Surface},
};
use std::f64::consts::FRAC_1_SQRT_2;

fn main() -> Result<()> {
    let k = Kernel::default();
    let plane = tensor(&[[0., 0., 1.], [3., 0., 1.]], &[0., 0., 1., 1.], 1, 4., false, false)?;
    let quarter = tensor(&[[2., 0., 1.], [2., 2., FRAC_1_SQRT_2], [0., 2., 1.]],
        &[0., 0., 0., 1., 1., 1.], 2, 3., true, false)?;
    let half = tensor(&[[2., 0., 1.], [2., 2., FRAC_1_SQRT_2], [0., 2., 1.],
        [-2., 2., FRAC_1_SQRT_2], [-2., 0., 1.]], &[0., 0., 0., 0.5, 0.5, 1., 1., 1.], 2, 3., true, false)?;
    let pole = tensor(&[[2., 0., 1.], [2., 2., FRAC_1_SQRT_2], [0., 2., 1.]],
        &[0., 0., 0., 1., 1., 1.], 2, 3., true, true)?;
    let conic = tensor(&[[0., 0., 1.], [1., 1., 10.], [2., 0., 1.]],
        &[0., 0., 0., 1., 1., 1.], 2, 1., true, false)?;
    let far = tensor(&[[1e6 - 100., 0., 1.], [1e6, 0., 1.], [1e6 + 0.00002, 0., 1.]],
        &[0., 0., 0.5, 1., 1.], 1, 1., false, false)?;

    let full = Extent2d::from_bounds(0., 0., 1., 1.);
    let inset = Extent2d::from_bounds(0.25, 0.2, 0.75, 0.8);
    for (name, surface, bounds, side) in [
        ("plane", &plane, inset, BoxSide::UMin),
        ("quarter", &quarter, full, BoxSide::VMin),
        ("half", &half, full, BoxSide::VMin),
        ("pole", &pole, full, BoxSide::VMax),
        ("axis", &quarter, inset, BoxSide::UMax),
    ] {
        print!("diameter-{name}");
        emit(surface.side_diameter(&k, &bounds, side)?);
        println!();
    }
    let left = Extent2d::from_bounds(0., 0., 0.5, 1.);
    let right = Extent2d::from_bounds(0.5, 0., 1., 1.);
    for (name, surface, bounds, side, rel) in [
        ("plane-u", &plane, inset, BoxSide::UMax, 1e-9),
        ("plane-v", &plane, inset, BoxSide::VMin, 1e-9),
        ("empty", &plane, full, BoxSide::UMin, 1e-9),
        ("arc-coarse", &half, left, BoxSide::UMax, 1e-4),
        ("arc-fine", &half, left, BoxSide::UMax, 1e-8),
        ("arc-backward", &half, right, BoxSide::UMin, 1e-7),
        ("conic", &conic, Extent2d::from_bounds(0., 0., 0.25, 1.), BoxSide::UMax, 1e-8),
        ("short-far", &far, left, BoxSide::UMax, 1e-8),
    ] {
        let answer = surface.length_across_side(&k, &bounds, side, rel)?;
        print!("length-{name}");
        emit(answer.enclosure);
        println!("\t{:.17e}\t{:.17e}\t{}\t{:.17e}", answer.truncation, answer.rounding,
            u8::from(answer.converged), answer.resolution);
    }
    Ok(())
}

fn tensor(profile: &[[f64; 3]], knots: &[f64], degree: usize, height: f64, circular: bool, pole: bool) -> Result<Surface> {
    let controls = profile.iter().map(|&[x, y, w]| {
        let (q, r, h) = if pole { (0., 0., height) }
            else if circular { (x, y, height) }
            else { (x, y + height, 0.) };
        vec![CPoint::new(x * w, y * w, 0., w), CPoint::new(q * w, r * w, h * w, w)]
    }).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(
        srf_basic::Surface::new(controls, degree, 1, knots.to_vec(), vec![0., 0., 1., 1.])?, circular)))
}

fn emit(bracket: Bracket) {
    print!("\t{:.17e}\t{:.17e}", bracket.lower, bracket.upper);
}
