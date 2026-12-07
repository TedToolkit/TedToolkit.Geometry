use super::coincident_spline_traces::record;
use solidcore::{
    Kernel,
    geom::extent2d::Extent2d,
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::surface::Surface,
};
use ssi::field::Bern;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    let b = surface(0., 0., 0., 0.)?;
    for (name, cu, cv, offset, swap) in [
        ("local-pair-touch", 0.42, 0.57, 0., false),
        ("local-pair-touch-swapped", 0.42, 0.57, 0., true),
        ("local-pair-touch-centered", 0.5, 0.5, 0., false),
        ("local-pair-separated", 0.42, 0.57, 0.00004, false),
        ("local-pair-small-loop", 0.42, 0.57, -0.00088, false),
    ] {
        let a = surface(cu, cv, 0.55, offset)?;
        let (first, second) = if swap { (&b, &a) } else { (&a, &b) };
        record(&kernel, name, (first, &unit), (second, &unit))?;
    }
    for (name, bend, first_domain, second_domain) in [
        ("local-pair-shallow", 0., Extent2d::from_bounds(0.1,0.29,0.95,0.92), Extent2d::from_bounds(0.2,0.23,0.85,0.81)),
        ("local-pair-curved-clip", 0.23, Extent2d::from_bounds(0.12,0.14,0.9,0.91), Extent2d::from_bounds(0.2,0.2,0.5,0.87)),
    ] {
        let a = shallow_surface(bend)?;
        record(&kernel, name, (&a, &first_domain), (&b, &second_domain))?;
    }
    let clip = Extent2d::from_bounds(0.32,0.2,0.7,0.77);
    for (name, u, v, rotation, offset, cropped) in [
        ("local-pair-saddle", 0.42, 0.57, 0., 0., false),
        ("local-pair-saddle-centered", 0.5, 0.5, 0., 0., false),
        ("local-pair-saddle-clipped", 0.42, 0.57, 0.2, 0., true),
        ("local-pair-saddle-open", 0.42, 0.57, 0.2, 0.00015, false),
    ] {
        let a = saddle_surface(u, v, rotation, offset)?;
        record(&kernel, name, (&a, &unit), (&b, if cropped { &clip } else { &unit }))?;
    }
    let a_clip = Extent2d::from_bounds(0.12,0.18,0.9,0.87);
    let b_clip = Extent2d::from_bounds(0.2,0.23,0.46,0.82);
    for (name, center, bend, offset, cropped) in [
        ("local-pair-valley-ruling", 0.42, 0., 0., false),
        ("local-pair-valley-centered", 0.5, 0., 0., false),
        ("local-pair-valley-curved", 0.33, 0.21, 0., true),
        ("local-pair-valley-apart", 0.42, 0., 0.00003, false),
        ("local-pair-valley-split", 0.42, 0., -0.00022, false),
    ] {
        let a = valley_surface(center, bend, offset)?;
        record(&kernel, name, (&a, if cropped { &a_clip } else { &unit }), (&b, if cropped { &b_clip } else { &unit }))?;
    }
    let meeting_clip = Extent2d::from_bounds(0.30,0.24,0.60,0.85);
    for (name, u, v, clipped) in [
        ("local-pair-valley-meeting", 0.42, 0.57, false),
        ("local-pair-valley-meeting-centered", 0.42, 0.5, false),
        ("local-pair-valley-meeting-clip", 0.42, 0.57, true),
    ] {
        let a = meeting_surface(u, v)?;
        record(&kernel, name, (&a, &unit), (&b, if clipped { &meeting_clip } else { &unit }))?;
    }
    Ok(())
}

fn surface(cu: f64, cv: f64, scale: f64, offset: f64) -> Result<Surface, Box<dyn Error>> {
    let square = |center: f64| [center * center, center * (center - 1.), (1. - center) * (1. - center)];
    let u = square(cu);
    let v = square(cv);
    let net = (0..3)
        .map(|i| {
            (0..3)
                .map(|j| {
                    let x = i as f64 / 2.;
                    let y = j as f64 / 2.;
                    CPoint::new(x, y, 0.15 * x * y + scale * (u[i] + v[j]) + offset, 1.)
                })
                .collect()
        })
        .collect();
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let spline = srf_basic::Surface::new(net, 2, 2, knots.clone(), knots)?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}

fn shallow_surface(bend: f64) -> Result<Surface, Box<dyn Error>> {
    let net = (0..3)
        .map(|i| {
            (0..3)
                .map(|j| {
                    let x = i as f64 / 2.;
                    let y = j as f64 / 2.;
                    let y2 = if j == 2 { 1. } else { 0. };
                    CPoint::new(x, y, 0.15 * x * y + 0.003 * (x - 0.42 - bend * y2), 1.)
                })
                .collect()
        })
        .collect();
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let spline = srf_basic::Surface::new(net, 2, 2, knots.clone(), knots)?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}

fn saddle_surface(u: f64, v: f64, rotation: f64, offset: f64) -> Result<Surface, Box<dyn Error>> {
    let square = |center: f64| [center * center, center * (center - 1.), (1. - center) * (1. - center)];
    let su = square(u);
    let sv = square(v);
    let net = (0..3)
        .map(|i| {
            (0..3)
                .map(|j| {
                    let x = i as f64 / 2.;
                    let y = j as f64 / 2.;
                    let gap = 0.55 * ((x-u) * (y-v) + rotation * (su[i]-sv[j])) + offset;
                    CPoint::new(x, y, 0.15*x*y + gap, 1.)
                })
                .collect()
        })
        .collect();
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let spline = srf_basic::Surface::new(net, 2, 2, knots.clone(), knots)?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}

fn valley_surface(center: f64, bend: f64, offset: f64) -> Result<Surface, Box<dyn Error>> {
    let f = Bern { du: 1, dv: 2, c: vec![-center, -center, -center-bend, 1.-center, 1.-center, 1.-center-bend] };
    let g = f.mul(&f);
    let net = (0..=g.du)
        .map(|i| {
            (0..=g.dv)
                .map(|j| {
                    let x = i as f64 / g.du as f64;
                    let y = j as f64 / g.dv as f64;
                    CPoint::new(x, y, 0.15*x*y + 0.55*g.c[i * (g.dv + 1) + j] + offset, 1.)
                })
                .collect()
        })
        .collect();
    let ku = vec![0.,0.,0.,1.,1.,1.];
    let kv = vec![0.,0.,0.,0.,0.,1.,1.,1.,1.,1.];
    let spline = srf_basic::Surface::new(net, g.du, g.dv, ku, kv)?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}

fn meeting_surface(u: f64, v: f64) -> Result<Surface, Box<dyn Error>> {
    let left = [u*u, u*(u-1.), (1.-u)*(1.-u)];
    let d = Bern { du: 0, dv: 1, c: vec![-v, 1.-v] };
    let square = d.mul(&d);
    let quartic = square.mul(&square);
    let net = (0..3)
        .map(|i| {
            (0..5)
                .map(|j| {
                    let x = i as f64 / 2.;
                    let y = j as f64 / 4.;
                    CPoint::new(x, y, 0.15*x*y + 0.55*left[i] - 0.16*quartic.c[j], 1.)
                })
                .collect()
        })
        .collect();
    let ku = vec![0.,0.,0.,1.,1.,1.];
    let kv = vec![0.,0.,0.,0.,0.,1.,1.,1.,1.,1.];
    let spline = srf_basic::Surface::new(net, 2, 4, ku, kv)?;
    Ok(Surface::from(BSplineSurface::from_nurb(spline, false)))
}
