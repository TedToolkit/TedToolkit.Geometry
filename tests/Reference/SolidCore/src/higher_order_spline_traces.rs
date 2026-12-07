use super::coincident_spline_traces::{plane, record};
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
    let crop = Extent2d::from_bounds(0.1, 0.15, 0.9, 0.85);
    let target = plane(Vec3::ZERO, Vec3::X, Vec3::Y, &crop);
    for (name, order, slope, transpose, offset) in [
        ("tangent-cubic-line", 3, 0., false, 0.),
        ("tangent-cubic-skew", 3, 0.2, false, 0.),
        ("tangent-quartic-skew", 4, 0.2, false, 0.),
        ("tangent-quartic-transposed", 4, -0.15, true, 0.),
        ("tangent-quartic-apart", 4, 0.2, false, 1e-4),
        ("tangent-quartic-split", 4, 0.2, false, -1e-4),
    ] {
        let source = height_surface(order, slope, transpose, offset)?;
        record(&kernel, name, (&source, &unit), (&target, &crop))?;
    }
    Ok(())
}

fn height_surface(order: usize, slope: f64, transpose: bool, offset: f64) -> Result<Surface, Box<dyn Error>> {
    let t = 0.35;
    let c = if transpose {
        vec![-t, 1. - t, -t - slope, 1. - t - slope]
    } else {
        vec![-t, -t - slope, 1. - t, 1. - t - slope]
    };
    let factor = Bern { du: 1, dv: 1, c };
    let power = (1..order).fold(factor.clone(), |p, _| p.mul(&factor));
    let net = (0..=order)
        .map(|i| {
            (0..=order)
                .map(|j| CPoint::new(i as f64 / order as f64, j as f64 / order as f64,
                    power.c[i * (order + 1) + j] + offset, 1.))
                .collect()
        })
        .collect();
    let mut knots = vec![0.; order + 1];
    knots.extend(std::iter::repeat_n(1., order + 1));
    let spline = srf_basic::Surface::new(net, order, order, knots.clone(), knots)?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}
