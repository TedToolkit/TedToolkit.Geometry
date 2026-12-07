use solidcore::{
    Kernel, Result, SolidError,
    geom::{extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{extend::{Continuity, ExtendRefusal}, side::BoxSide, surface::Surface},
};
use std::f64::consts::FRAC_1_SQRT_2;

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let full = Extent2d::from_bounds(0., 0., 1., 1.);
    let parabola = extrusion(&[[0., 0., 1.], [0.5, 0., 1.], [1., 1., 1.]], false)?;
    let circle = extrusion(&[[2., 0., 1.], [2., 2., FRAC_1_SQRT_2], [0., 2., 1.]], true)?;
    let different = surface(&[
        [[0., 0., 0., 1.], [0., 0., 1., 1.]],
        [[0.5, 0., 0., 1.], [0.5, 0., 1., 2.]],
        [[1., 1., 0., 1.], [1., 1., 1., 1.]],
    ], 2, true)?;
    let varying = surface(&[
        [[0., 0., 0., 1.], [0., 1., 0., 1.]],
        [[1., 0., 0., 1.], [2., 1., 0., 1.]],
    ], 1, false)?;
    let linear = extrusion(&[[0., 0., 1.], [1., 0., 1.]], false)?;
    let bent = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        [[0., 0.], [0.3, 0.1], [0.7, 0.2], [1., 1.]].into_iter().map(|[x, y]|
            vec![CPoint::new(x, y, 0., 1.), CPoint::new(x, y, 1., 1.)]).collect(),
        2, 1, vec![0., 0., 0., 0.4, 1., 1., 1.], vec![0., 0., 1., 1.])?, false));
    let piecewise = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        [(0., 1.), (0.4, 2.), (1., 1.5)].into_iter().map(|(z, w)|
            vec![CPoint::new(1., 1., z, 1.), CPoint::new(0.5 * w, 0., z * w, w), CPoint::new(0., 0., z, 1.)]).collect(),
        1, 2, vec![0., 0., 0.4, 1., 1.], vec![0., 0., 0., 1., 1., 1.])?, true));
    for (name, body, side, mode, distance, at) in [
        ("natural-high", &parabola, BoxSide::UMax, Continuity::Natural, 0.75, full),
        ("natural-low", &parabola, BoxSide::UMin, Continuity::Natural, 0.75, full),
        ("natural-circle", &circle, BoxSide::UMax, Continuity::Natural, 0.45, full),
        ("ruled-plane-row", &parabola, BoxSide::UMax, Continuity::Ruled, 3., full),
        ("ruled-circle", &circle, BoxSide::UMin, Continuity::Ruled, 50., full),
        ("ruled-different-ratios", &different, BoxSide::UMax, Continuity::Ruled, 0.1, full),
        ("partial-midpoint", &varying, BoxSide::UMax, Continuity::Natural, 0.35,
            Extent2d::from_bounds(0., 0.2, 1., 0.4)),
        ("natural-v-low", &varying, BoxSide::VMin, Continuity::Natural, 0.4, full),
        ("tangent-high", &parabola, BoxSide::UMax, Continuity::Tangent, 0.8, full),
        ("curvature-low", &parabola, BoxSide::UMin, Continuity::Curvature, 0.7, full),
        ("tangent-circle", &circle, BoxSide::UMax, Continuity::Tangent, 0.45, full),
        ("tangent-multiple-mirrors", &linear, BoxSide::UMax, Continuity::Tangent, 8., full),
        ("curvature-across-knot", &bent, BoxSide::UMax, Continuity::Curvature, 3., full),
        ("ruled-product-high", &different, BoxSide::UMax, Continuity::Ruled, 1e3, full),
        ("ruled-product-piecewise-low", &piecewise, BoxSide::VMin, Continuity::Ruled, 300., full),
    ] {
        let e = body.extended_by_distance_at(&kernel, &full, &at, side, mode, distance)?
            .expect("the extension must be proved");
        if name.starts_with("ruled-product-") {
            assert!(e.source > 0.);
        } else {
            assert_eq!(e.source, 0.);
        }
        let after = e.surface.natural_uv_domain_with_nurb(&kernel)?;
        let target = side.at(&after);
        let joint = side.at(&full);
        let length = e.across.enclosure;
        print!("{name}\t1");
        emit([target, length.lower, length.upper, e.extension]);
        let middle = side.point(&at, 0.5);
        for fraction in [0., 0.3, 0.7, 1.] {
            let parameter = joint + fraction * (target - joint);
            let uv = if side.is_u() { Vec2::new(parameter, middle.y) } else { Vec2::new(middle.x, parameter) };
            let p = e.surface.evaluate_point(&kernel, uv)?;
            emit([p.x, p.y, p.z]);
        }
        if name.starts_with("ruled-product-") {
            emit([e.source]);
        }
        println!();
    }

    assert!(parabola.extended_by_distance(&kernel, &full, BoxSide::UMax, Continuity::Natural, 1e-12)?.is_none());
    println!("below-resolution\t0");
    let heavy = extrusion(&[[0., 0., 1.], [1., 1., 3.4], [2., 1., 1.8], [3., 0., 1.]], true)?;
    let Err(SolidError::ExtendRefused { refusal: ExtendRefusal::WeightVanishes, distance: Some(limit), .. }) =
        heavy.extended_by_distance(&kernel, &full, BoxSide::UMax, Continuity::Natural, 1e6) else {
            panic!("expected weight refusal and shorter certified distance");
        };
    print!("weight-refusal\t2");
    emit([limit]);
    println!();
    let retried = heavy.extended_by_distance(&kernel, &full, BoxSide::UMax, Continuity::Natural, limit)?
        .expect("the distance in the refusal must work when retried");
    let end = retried.surface.natural_uv_domain_with_nurb(&kernel)?.u_max();
    let p = retried.surface.evaluate_point(&kernel, Vec2::new(end, 0.5))?;
    print!("weight-retry\t1");
    emit([end, p.x, p.y, p.z, retried.across.enclosure.lower, retried.across.enclosure.upper,
        retried.extension]);
    println!();
    Ok(())
}

fn extrusion(profile: &[[f64; 3]], rational: bool) -> Result<Surface> {
    let rows: Vec<_> = profile.iter().map(|&[x, y, w]| [[x, y, 0., w], [x, y, 1., w]]).collect();
    surface(&rows, profile.len() - 1, rational)
}

fn surface(rows: &[[[f64; 4]; 2]], degree: usize, rational: bool) -> Result<Surface> {
    let net = rows.iter().map(|row| row.iter().map(|&[x, y, z, w]|
        CPoint::new(x * w, y * w, z * w, w)).collect()).collect();
    let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
    Ok(Surface::from(BSplineSurface::from_nurb(
        srf_basic::Surface::new(net, degree, 1, knots, vec![0., 0., 1., 1.])?, rational)))
}

fn emit<const N: usize>(values: [f64; N]) {
    for value in values {
        print!("\t{value:.17e}");
    }
}
