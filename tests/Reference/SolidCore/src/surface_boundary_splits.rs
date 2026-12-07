use solidcore::nurbs::b_spline_curve::KnotType;
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType};
use solidcore::surface::surface::Surface;
use solidcore::{Kernel, Point3};

fn main() -> solidcore::Result<()> {
    let k = Kernel::default();
    let plane = quadratic(|_, _, _, _| 0.)?;
    let saddle = quadratic(|_, _, u, v| 3. * u * v)?;
    let bulge = quadratic(|i, j, _, _| if i == 1 && j == 1 { 4. } else { 0. })?;
    let weight = 0.5f64.sqrt();
    let points: Vec<_> = [(5., 0.), (5., 5.), (0., 5.)].into_iter()
        .flat_map(|(x, y)| [Point3::new(x, y, 0.), Point3::new(x, y, 10.)]).collect();
    let rational = Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 2, v_degree: 1, control_points: &points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[3, 3], v_multiplicities: &[2, 2], u_knots: &[0., 1.], v_knots: &[0., 10.],
        knot_type: KnotType::Unspecified, weights: Some(&[1., 1., weight, weight, 1., 1.]), uv_domain: None,
    })?);
    use SurfParamType::{U, V};
    for (key, surface, direction) in [("plane-u", &plane, U), ("plane-v", &plane, V),
        ("rational-u", &rational, U), ("rational-v", &rational, V)] {
        let (first, second) = surface.create_iso_boundaries(&k, direction, 0.01)?.unwrap();
        let mut values = Vec::new();
        for curve in [first, second] {
            for i in 0..=4 {
                let parameter = curve.natural_interval().evaluate(f64::from(i) / 4.);
                let p = curve.evaluate_point(&k, parameter)?;
                values.extend([parameter, p.x, p.y, p.z]);
            }
        }
        row(key, values);
    }

    // Rust takes the fixed direction. The C# API names the varying axis.
    for (key, surface, fixed, chord, angle, length, diagonals) in [
        ("flat", &plane, V, 0.01, 10., 0., false),
        ("length-plane", &plane, V, 0., 0., 0.26, false),
        ("saddle-off", &saddle, V, 0.01, 0., 0., false),
        ("saddle-u", &saddle, V, 0.01, 0., 0., true),
        ("saddle-v", &saddle, U, 0.01, 0., 0., true),
        ("bulge-interior", &bulge, V, 0.025, 0., 0., false),
        ("bulge-length", &bulge, V, 0.025, 0., 0.4, true),
        ("rational-angle", &rational, V, 0., 22.5, 0., false),
    ] {
        let domain = surface.natural_uv_domain_with_nurb(&k)?;
        row(key, surface.find_tessellation_splits(&k, fixed, &domain, chord, angle, length, diagonals)?);
    }
    let domain = plane.natural_uv_domain_with_nurb(&k)?;
    let exceeds_budget = plane.find_tessellation_splits(&k, U, &domain, 0.01, 0., 1e-100, false).is_err();
    row("length-refused", [if exceeds_budget { 1. } else { 0. }]);
    Ok(())
}

fn quadratic(height: impl Fn(usize, usize, f64, f64) -> f64) -> solidcore::Result<Surface> {
    let mut points = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            let (u, v) = (i as f64 / 2., j as f64 / 2.);
            points.push(Point3::new(u, v, height(i, j, u, v)));
        }
    }
    Ok(Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 2, v_degree: 2, control_points: &points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[3, 3], v_multiplicities: &[3, 3], u_knots: &[0., 1.], v_knots: &[0., 1.],
        knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?))
}

fn row(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
