use solidcore::{
    Kernel, Result, SolidError,
    curve::curve::Curve,
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, vector2d::Vec2},
    math::Vec3,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::CPoint, srf_basic},
    surface::{
        cone::Cone,
        extend::{Continuity, ExtendRefusal, ExtendedSides, SideExtension},
        offset_surface::{OffsetSurface, SS_UNKNOWN},
        plane::Plane,
        side::BoxSide,
        sphere::{Sphere, SphereOptions},
        surf_of_revolution::SurfOfRevolution,
        surface::{Surface, SurfaceKind},
        torus::{Torus, TorusOptions},
    },
};
use std::f64::consts::FRAC_1_SQRT_2;

fn main() -> Result<()> {
    use BoxSide::{UMax, UMin, VMax};
    use Continuity::{Curvature, Natural, Tangent};
    let k = Kernel::default();
    let quarter = spline(&[
        [[2., 0., 0., 1.], [2., 0., 1., 1.]],
        [[2., 2., 0., FRAC_1_SQRT_2], [2., 2., 1., FRAC_1_SQRT_2]],
        [[0., 2., 0., 1.], [0., 2., 1., 1.]],
    ], true)?;
    let triangle = spline(&[
        [[0., 0., 0., 1.], [0., 0., 0., 1.]],
        [[1., 0., 0., 1.], [1., 1., 0., 1.]],
        [[2., 0., 0., 1.], [2., 2., 0., 1.]],
    ], false)?;
    let offset = Surface::from(OffsetSurface::new(&k, 0.2, quarter.clone(), true, SS_UNKNOWN)?);
    let unbounded = Surface::from(Plane::from_normal(Vec3::new(0., 0., 3.), Vec3::Z));
    let plane = Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(2., 0.5),
        &Extent2d::from_bounds(0., 0., 1., 4.)));
    let make_cylinder = |turn| -> Result<Surface> {
        let axes = Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Y);
        let mut cylinder = Cone::create_canonical(&k, &axes, 2., 2., 3., false, false)?;
        cylinder.adjust_step_uv_domain(&k, &Extent2d::from_bounds(0., 0., turn, 3.))?;
        Ok(Surface::from(cylinder))
    };
    let full = make_cylinder(360.)?;
    let open = make_cylinder(90.)?;
    let axes = Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Y);
    let mut cone = Cone::create_canonical(&k, &axes, 2., 1., 1., false, false)?;
    cone.adjust_step_uv_domain(&k, &Extent2d::from_bounds(0., 0., 90., 1.))?;
    let cone = Surface::from(cone);
    let sphere = Surface::from(Sphere::new(&k, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., -45., 90., 45.), 2., SphereOptions::default())?);
    let pole = Surface::from(Sphere::new(&k, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., 0., 180., 90.), 10., SphereOptions::default())?);
    let torus = Surface::from(Torus::new(&k, Vec3::new(800., -300., 900.), Vec3::Z, Vec3::X,
        Extent2d::from_bounds(0., 30., 4., 36.), 6., 2., TorusOptions::default())?);
    let torus_offset = Surface::from(OffsetSurface::new(&k, 0.2, torus.clone(), true, SS_UNKNOWN)?);
    let tube = Surface::from(Torus::new(&k, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., 0., 90., 270.), 5., 1., TorusOptions::default())?);
    let profile = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(
        vec![CPoint::new(2., 0., 0., 1.), CPoint::new(2., 0., 1., 1.)], 1, vec![0., 0., 1., 1.])?, 3, false));
    let mut revolution = SurfOfRevolution::new(&k, profile, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., 0., 90., 1.), false)?;
    revolution.make_nurb(&k)?;
    let revolution = Surface::from(revolution);
    for (name, surface, asked, how, distance, own_net) in [
        ("spline-all", &quarter, &BoxSide::ALL[..], Natural, 1., false),
        ("spline-one", &quarter, &[VMax][..], Tangent, 1., false),
        ("spline-tiny", &quarter, &[UMax][..], Natural, 1e-12, false),
        ("collapsed", &triangle, &BoxSide::ALL[..], Natural, 0.5, false),
        ("offset", &offset, &BoxSide::ALL[..], Natural, 0.2, false),
        ("plane-unbounded", &unbounded, &BoxSide::ALL[..], Tangent, 1., false),
        ("plane-widened", &plane, &BoxSide::ALL[..], Natural, 1., false),
        ("plane-spline", &plane, &BoxSide::ALL[..], Tangent, 1., true),
        ("cylinder-full", &full, &BoxSide::ALL[..], Natural, 1., false),
        ("cylinder-capped", &open, &[UMax, UMin][..], Curvature, 5., false),
        ("revolution-open", &revolution, &BoxSide::ALL[..], Tangent, 0.5, false),
        ("cone-capped", &cone, &BoxSide::ALL[..], Tangent, 5., false),
        ("sphere-capped", &sphere, &BoxSide::ALL[..], Curvature, 5., false),
        ("sphere-pole-row", &pole, &[UMin, UMax, VMax][..], Natural, 1., false),
        ("torus-small", &torus, &BoxSide::ALL[..], Natural, 1.5, false),
        ("torus-tube-cap", &tube, &[VMax][..], Natural, 2., false),
        ("torus-offset", &torus_offset, &BoxSide::ALL[..], Tangent, 0.25, false),
    ] {
        let result = if own_net { surface.extended_sides_keeping_parameters(&k, asked, how, distance)? }
            else { surface.extended_sides(&k, asked, how, distance)? };
        observe(name, &k, result)?;
    }
    let narrow = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        [0.0, 0.5, 1.0].into_iter().map(|u| [0.0, 1.0].into_iter().map(|v| CPoint::new(
            2.009227715334107e-7 + 1e-6 * u, 8.538757715081911e-7 + 1e-6 * v,
            -7.006783908209526e-7 + 1e-6 * (0.125 * u * v + 0.0625 * u * u), 1.)).collect()).collect(),
        2, 1, vec![-4., -4., -4., -2., -2., -2.], vec![-2., -2., -0.5, -0.5])?, false));
    let request = |distance| narrow.extended_sides_keeping_parameters(&k, &BoxSide::ALL, Continuity::Ruled, distance);
    let Err(SolidError::ExtendRefused { refusal: ExtendRefusal::NotExact, distance: Some(named), .. }) = request(5e7)
        else { panic!("expected a shorter distance for the complete multi-side extension") };
    let retried = request(named)?;
    assert!(retried.sides.iter().all(|side| matches!(side, SideExtension::Extended(_))));
    println!("retry\t{named:.17e}");
    Ok(())
}

fn spline(rows: &[[[f64; 4]; 2]], rational: bool) -> Result<Surface> {
    let net = rows.iter().map(|row| row.iter().map(|&[x, y, z, w]|
        CPoint::new(x * w, y * w, z * w, w)).collect()).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 2, 1,
        vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, rational)))
}

fn observe(name: &str, k: &Kernel, result: ExtendedSides) -> Result<()> {
    let kind = match result.surface.kind() {
        SurfaceKind::BSpline(_) => 1.,
        SurfaceKind::Plane(_) => 2.,
        SurfaceKind::OffsetSurface(_) => 3.,
        _ => panic!("unexpected extension kind for {name}"),
    };
    print!("{name}");
    emit([kind, result.source, result.extension]);
    for side in result.sides {
        emit(match side {
            SideExtension::NotAsked => [0., 0., 0.],
            SideExtension::Extended(a) => [1., a.enclosure.lower, a.enclosure.upper],
            SideExtension::Closed => [2., 0., 0.],
            SideExtension::Collapsed => [3., 0., 0.],
            SideExtension::Unbounded => [4., 0., 0.],
            SideExtension::AroundAxis => [5., 0., 0.],
            SideExtension::UpToLimit(a) => [6., a.enclosure.lower, a.enclosure.upper],
            SideExtension::Unchanged => [7., 0., 0.],
        });
    }
    if name != "plane-unbounded" {
        let domain = result.surface.natural_uv_domain_with_nurb(k)?;
        emit([domain.min().x, domain.min().y, domain.max().x, domain.max().y]);
        for side in BoxSide::ALL {
            let uv = side.point(&domain, 0.5);
            let point = result.surface.evaluate_point(k, uv)?;
            emit([point.x, point.y, point.z]);
        }
    }
    println!();
    Ok(())
}

fn emit<const N: usize>(values: [f64; N]) {
    for value in values {
        print!("\t{value:.17e}");
    }
}
