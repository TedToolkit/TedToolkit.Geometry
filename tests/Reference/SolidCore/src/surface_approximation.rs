use solidcore::geom::vector2d::Point2;
use solidcore::nurbs::b_spline_curve::KnotType;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::surface::offset_surface::OffsetSurface;
use solidcore::surface::surface::Surface;
use solidcore::{Kernel, Point3};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let k = Kernel::default();
    let bilinear = Surface::from(spline(1,
        &[Point3::ZERO, Point3::new(0.0, 1.0, 0.2), Point3::new(1.0, 0.0, 0.1), Point3::new(1.0, 1.0, 0.0)],
        &[0.0, 1.0], &[2, 2], 1.0, None)?);
    let domain = bilinear.natural_uv_domain_with_nurb(&k)?;
    let patch = bilinear.compute_cubic_bezier_approx(&k, &domain)?;
    row("bilinear-controls", patch.points.iter().flatten().flat_map(|p| [p.x, p.y, p.z]));
    observe(&k, "exact-copy", &bilinear, 1e-6, 3, true)?;
    observe(&k, "bilinear", &bilinear, 1e-6, 3, false)?;

    let wave_controls: Vec<_> = [(0., 0.), (2., 0.4), (4., -0.4), (6., 0.4), (8., -0.4), (10., 0.)]
        .into_iter().flat_map(|(x, z)| [Point3::new(x, 0., z), Point3::new(x, 10., z)]).collect();
    let basis = spline(3, &wave_controls, &[0., 1. / 3., 2. / 3., 1.], &[4, 1, 1, 4], 10., None)?;
    let wave = Surface::from(OffsetSurface::new(&k, 0.5, basis.into(), true, 0)?);
    observe(&k, "wave", &wave, 1e-3, 3, false)?;
    observe(&k, "wave-refused", &wave, 1e-3, 0, false)?;

    let quarter_controls: Vec<_> = [(5., 0.), (5., 5.), (0., 5.)]
        .into_iter().flat_map(|(x, y)| [Point3::new(x, y, 0.), Point3::new(x, y, 10.)]).collect();
    let weight = 0.5f64.sqrt();
    let basis = spline(2, &quarter_controls, &[0., 1.], &[3, 3], 10., Some(&[1., 1., weight, weight, 1., 1.]))?;
    let quarter = Surface::from(OffsetSurface::new(&k, 2., basis.into(), true, 0)?);
    observe(&k, "quarter", &quarter, 1e-3, 3, false)?;
    Ok(())
}

fn spline(degree: usize, points: &[Point3], knots: &[f64], mults: &[usize], width_v: f64,
    weights: Option<&[f64]>) -> solidcore::Result<BSplineSurface> {
    BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: degree, v_degree: 1, control_points: points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: mults, v_multiplicities: &[2, 2], u_knots: knots, v_knots: &[0., width_v],
        knot_type: KnotType::Unspecified, weights, uv_domain: None,
    })
}

fn observe(k: &Kernel, name: &str, source: &Surface, tolerance: f64, level: usize, reuse: bool) -> solidcore::Result<()> {
    let fit = source.approximate_surface_ignoring_status(k, tolerance, level, reuse)?;
    let Some(surface) = fit.surface else {
        row(name, [0., fit.achieved_tol]);
        return Ok(());
    };
    let domain = source.natural_uv_domain_with_nurb(k)?;
    let mut result = vec![1., fit.achieved_tol];
    for (u, v) in [(0., 0.), (0.1, 0.2), (0.5, 0.5), (0.83, 0.9), (1., 1.)] {
        let uv = domain.evaluate(u, v);
        let p = surface.evaluate_point(k, Point2::new(uv.x, uv.y))?;
        result.extend([p.x, p.y, p.z]);
    }
    row(name, result);
    Ok(())
}

fn row(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
