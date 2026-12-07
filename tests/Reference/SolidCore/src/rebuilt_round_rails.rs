// Records the pinned offset-section solver's ball centers and both unoffset contacts.

use std::error::Error;

use solidcore::{
    Kernel, Vec3,
    blend::fillet_intersector::flush_crv,
    blend::fillet_section::{series::Trunc, station::{StationOptions, gn_solve_station_with}},
    curve::curve::Curve,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{plane::Plane, surface::Surface},
};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let domain = Extent2d::from_bounds(-8., -8., 8., 8.);
    let mut bottom = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &domain);
    bottom.make_nurb()?;
    let bottom = Surface::from(bottom);
    let mut side = Plane::new(Vec3::ZERO, Vec3::X, Vec3::Z, Vec2::new(1., 1.), &domain);
    side.make_nurb()?;
    let side = Surface::from(side);

    print!("open-wedge");
    for x in [0.25, 0.35, 1.1, 1.65, 2.3, 2.8] {
        let center = Vec3::new(x, 0.4, 0.4);
        emit(&k, [&bottom, &side], center, Vec3::X, [x, 0.4, x, 0.4], [1., -1.])?;
    }
    println!();
    emit_flush(&k)?;

    let lower = cylinder_quarter([0., -1.], [1., 0.])?;
    let upper = cylinder_quarter([1., 0.], [0., 1.])?;
    print!("curved-seam");
    for angle in [5.7_f64, 5.84, 6.08, 6.15, 6.36, 6.6, 6.75] {
        let (s, c) = angle.sin_cos();
        let center = Vec3::new(2.6 * c, 2.6 * s, 0.4);
        let (cylinder, start) = if angle < std::f64::consts::TAU { (&lower, 1.5 * std::f64::consts::PI) }
            else { (&upper, std::f64::consts::TAU) };
        let u = (angle - start) / std::f64::consts::FRAC_PI_2;
        emit(&k, [cylinder, &bottom], center, Vec3::new(-s, c, 0.), [u, 0.4, center.x, center.y], [-1., 1.])?;
    }
    println!();
    Ok(())
}

fn emit_flush(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let a = 0.25;
    let b = 1.1;
    let c = 2.8;
    let x = [a, a + (b-a)/3., b - (b-a)/3., b, b + (c-b)/3., c - (c-b)/3., c];
    let mut curves = Vec::new();
    for (dimension, y, z) in [(3, 0.4, 0.4), (3, 0.4, 0.), (3, 0., 0.4), (2, 0.4, 0.), (2, 0.4, 0.)] {
        let controls = x.map(|x| Vec3::new(x, y, z));
        flush_crv(dimension, &controls, &[0.,1.,2.], &mut curves)?;
    }
    let curves = curves.into_iter().map(Curve::from).collect::<Vec<_>>();
    print!("flush-wedge");
    for t in [0., 0.25, 0.67, 1., 1.2, 1.5, 2.] {
        print!("\t{t:.17e}");
        for curve in &curves {
            let p = curve.evaluate_point(k, t)?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
    }
    println!();
    Ok(())
}

fn cylinder_quarter(a: [f64; 2], b: [f64; 2]) -> Result<Surface, Box<dyn Error>> {
    let net = [(a, 1.), ([a[0] + b[0], a[1] + b[1]], 0.5f64.sqrt()), (b, 1.)].into_iter()
        .map(|([x,y], w)| vec![CPoint::new(3. * x * w, 3. * y * w, 0., w), CPoint::new(3. * x * w, 3. * y * w, 3. * w, w)])
        .collect();
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 2, 1,
        vec![0.,0.,0.,1.,1.,1.], vec![0.,0.,3.,3.])?, false)))
}

fn emit(k: &Kernel, surfaces: [&Surface; 2], target: Vec3, tangent: Vec3, seed: [f64; 4], sign: [f64; 2])
    -> Result<(), Box<dyn Error>> {
    let guide = BSplineCurve::create_line_segment(3, target - tangent, target + tangent)?;
    let (station, _) = gn_solve_station_with(k, surfaces, &guide, 0.5, seed, [0.4, 0.4], sign,
        Trunc::new(0, 1)?, 1e-11, StationOptions { top: 1, ..StationOptions::default() }).0?;
    for group in [&station.v, &station.f[0], &station.f[1]] {
        for position in &group.a {
            print!("\t{:.17e}", position.at(0, 0));
        }
    }
    Ok(())
}
