pub use solidcore::{geom, math};

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/topology/brep/validation/spatial.rs"]
mod spatial;

use geom::extent3d::Extent3d;
use solidcore::{
    Kernel, Result, Vec3,
    curve::curve::Curve,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::{CPoint, NOW}, srf_basic},
    query::curve_surface_gap::{curve_uv_gap_bound, trim_image_gap_bound},
    surface::surface::Surface,
};

fn main() -> Result<()> {
    let search = spatial::SpatialIndex::new((0..33).map(|ordinal| {
        if ordinal == 3 || ordinal == 25 {
            None
        } else {
            let x = f64::from(32 - ordinal) * 0.25;
            Some(Extent3d::from_bounds(x, -1., 0., x + 0.25, 1., 0.))
        }
    }));
    emit_indices("search-point", search.near_point(Vec3::new(4.5, 0., 0.), 0.25));
    emit_indices("search-box", search.boxes_in_box(&Extent3d::from_bounds(4., 0., 0.25, 5., 0., 0.25), 0.25));
    emit_indices("search-invalid", search.near_point(Vec3::new(0., 0., 0.), f64::NAN));
    let extreme = spatial::SpatialIndex::new((-8..=8).map(|i| {
        let x = if i == 0 { f64::MAX } else { (f64::from(i) / 8.) * f64::MAX };
        Some(Extent3d::from_point(Vec3::new(x, 0., 0.)))
    }));
    emit_indices("search-overflow", extreme.near_point(Vec3::new(f64::MAX, 0., 0.), f64::MAX));

    let kernel = Kernel::default();
    let surface = surface_net(&[(0., 0., 1.), (1., 2., 1.)], vec![0., 0., 1., 1.], false)?;
    let trim = curve(1, &[(0.25, 0.25, 0., 1.), (0.75, 0.75, 0., 1.)], false, 2)?;
    let spatial = curve(2, &[(0.25, 0.25, 0.125, 1.), (0.5, 0.5, 0.375, 1.), (0.75, 0.75, 1.125, 1.)], false, 3)?;
    emit_gap(&kernel, "bilinear-gap", &surface, &spatial, &trim)?;
    let offset = 1. / 64.;
    let spatial = curve(2, &[(0.25, 0.25, 0.125 + offset, 1.), (0.5, 0.5, 0.375 + offset, 1.),
        (0.75, 0.75, 1.125 + offset, 1.)], false, 3)?;
    emit_gap(&kernel, "bilinear-offset", &surface, &spatial, &trim)?;

    let target = surface_net(&[(0., 0., 1.), (1., 2., 2.)], vec![0., 0., 1., 1.], true)?;
    let trim = curve(1, &[(0., 0.5, 0., 1.), (1., 0.5, 0., 2.)], true, 2)?;
    let spatial = curve(1, &[(0., 0.5, 0., 1.), (1., 0.5, 1., 4.)], true, 3)?;
    emit_gap(&kernel, "rational-gap", &target, &spatial, &trim)?;

    let target = surface_net(&[(0., 0., 1.), (0.25, 0., 1.), (1., 0., 1.)], vec![0., 0., 0.5, 1., 1.], false)?;
    let trim = curve(1, &[(0., 0.5, 0., 1.), (1., 0.5, 0., 1.)], false, 2)?;
    let spatial = curve(1, &[(0., 0.5, 0., 1.), (1., 0.5, 0., 1.)], false, 3)?;
    emit_gap(&kernel, "multicell-gap", &target, &spatial, &trim)?;
    let target = surface_net(&[(0., 0., 1.), (1., 0., 1.)], vec![0., 0., 1., 1.], false)?;
    let spatial = BSplineCurve::from_nurb(crv_basic::Curve::new(
        vec![point(0., 0.5, 0., 1., false), point(0.5, 0.5, 0., 1., false),
             point(0.5 + 1./1024., 0.5, 1./64., 1., false), point(0.5 + 1./512., 0.5, 0., 1., false),
             point(1., 0.5, 0., 1., false)], 1, vec![0., 0., 0.5, 0.5 + 1./1024., 0.5 + 1./512., 1., 1.])?, 3, false);
    emit_gap(&kernel, "spike-gap", &target, &spatial, &trim)?;
    Ok(())
}

fn emit_indices(name: &str, indices: Vec<usize>) {
    print!("{name}");
    for index in indices { print!("\t{index}"); }
    println!();
}

fn curve(degree: usize, controls: &[(f64, f64, f64, f64)], rational: bool, dim: u64) -> Result<BSplineCurve> {
    let mut knots = vec![0.; degree + 1];
    knots.extend(vec![1.; degree + 1]);
    let points = controls.iter().map(|&(x, y, z, w)| point(x, y, z, w, rational)).collect();
    Ok(BSplineCurve::from_nurb(crv_basic::Curve::new(points, degree, knots)?, dim, false))
}

fn surface_net(rows: &[(f64, f64, f64)], knots: Vec<f64>, rational: bool) -> Result<Surface> {
    let points = rows.iter().map(|&(x, z, w)| vec![point(x, 0., 0., w, rational), point(x, 1., z, w, rational)]).collect();
    let net = srf_basic::Surface::new(points, 1, 1, knots, vec![0., 0., 1., 1.])?;
    Ok(Surface::from(BSplineSurface::from_nurb(net, false)))
}

fn point(x: f64, y: f64, z: f64, w: f64, rational: bool) -> CPoint {
    if rational { CPoint::new(x * w, y * w, z * w, w) } else { CPoint::new(x, y, z, NOW) }
}

fn emit_gap(k: &Kernel, name: &str, surface: &Surface, curve: &BSplineCurve, trim: &BSplineCurve) -> Result<()> {
    let paired = curve_uv_gap_bound(k, curve, trim, surface, [0., 1.], 1e-9)?;
    let image = trim_image_gap_bound(k, surface, &Curve::from(curve.clone_exact()), &Curve::from(trim.clone_exact()),
        [0., 1.], 1e-9)?;
    let mut sample = 0.0_f64;
    let sites = (0..=256).map(|i| f64::from(i) / 256.).chain(curve.gw_nurb().unwrap().knots().iter().copied());
    for t in sites {
        let uv = trim.evaluate_point(t)?;
        let lift = surface.evaluate_point(k, math::Point2::new(uv.x, uv.y))?;
        sample = sample.max(lift.distance(curve.evaluate_point(t)?));
    }
    print!("{name}");
    for bound in [paired, image] {
        print!("\t{}\t{:.17e}", u32::from(bound.is_some()), bound.unwrap_or(0.));
    }
    println!("\t{sample:.17e}");
    Ok(())
}
