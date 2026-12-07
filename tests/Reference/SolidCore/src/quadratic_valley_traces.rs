use super::coincident_spline_traces::{cylinder, plane, record};
use solidcore::{
    Kernel, Vec3,
    geom::extent2d::Extent2d,
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::surface::Surface,
};
use ssi::field::Bern;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    let target = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &unit);
    let inner = Extent2d::from_bounds(0.05, 0.02, 0.95, 0.95);
    let trimmed = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &inner);
    for (name, du, dv, coefficients, multiplier, offset) in [
        ("valley-ruling", 1, 1, vec![-0.35, -0.35, 0.65, 0.65], 1., 0.),
        ("valley-concave", 1, 1, vec![-0.3, 0.7, -0.45, 0.55], -1., 0.),
        ("valley-curved", 1, 2, vec![-0.3, -0.3, -0.6, 0.7, 0.7, 0.4], 1., 0.),
        ("valley-apart", 1, 1, vec![-0.35, -0.55, 0.65, 0.45], 1., 1e-5),
        ("valley-split", 1, 1, vec![-0.35, -0.55, 0.65, 0.45], 1., -1e-6),
        ("valley-partial-split", 1, 1, vec![-0.2, -1.3, 0.8, -0.3], 1., -0.01),
        ("valley-meeting", 1, 2, vec![-0.45, -0.45, -0.45, 0.55, 0.55, 0.55], 1., 0.),
    ] {
        let factor = Bern { du, dv, c: coefficients };
        let mut field = factor.mul(&factor);
        for coefficient in &mut field.c {
            *coefficient = multiplier * *coefficient + offset;
        }
        if name == "valley-meeting" {
            let quartic = [0.0625, -0.0625, 0.0625, -0.0625, 0.0625];
            for (i, coefficient) in field.c.iter_mut().enumerate() {
                *coefficient -= 0.16 * quartic[i % 5];
            }
        }
        let source = height_surface(&field)?;
        let compared = if name == "valley-concave" { (&trimmed, &inner) } else { (&target, &unit) };
        record(&kernel, name, (&source, &unit), compared)?;
    }

    let round = cylinder(&kernel, 0., 0., 360.)?;
    let domain = round.natural_uv_domain_if_built();
    let strip = Extent2d::from_bounds(-0.5, 0., 0.5, 1.);
    let support = plane(Vec3::Y, Vec3::X, Vec3::Z, &strip);
    record(&kernel, "valley-knot-ruling", (&round, &domain), (&support, &strip))?;
    Ok(())
}

fn height_surface(field: &Bern) -> Result<Surface, Box<dyn Error>> {
    let net = (0..=field.du)
        .map(|i| {
            (0..=field.dv)
                .map(|j| CPoint::new(i as f64 / field.du as f64, j as f64 / field.dv as f64,
                    field.c[i * (field.dv + 1) + j], 1.))
                .collect()
        })
        .collect();
    let knots = |degree| {
        let mut values = vec![0.; degree + 1];
        values.extend(std::iter::repeat_n(1., degree + 1));
        values
    };
    let spline = srf_basic::Surface::new(net, field.du, field.dv, knots(field.du), knots(field.dv))?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}
