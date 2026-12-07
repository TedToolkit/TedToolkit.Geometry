use solidcore::{
    Kernel, Result, SolidError,
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, vector2d::Vec2},
    math::Vec3,
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{
        cone::Cone,
        extend::{Continuity, ExtendRefusal, Extended},
        offset_surface::{OffsetSurface, SS_UNKNOWN},
        plane::Plane,
        side::BoxSide,
        sphere::{Sphere, SphereOptions},
        surface::{Surface, SurfaceKind},
        torus::{Torus, TorusOptions},
    },
};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};

fn main() -> Result<()> {
    let k = Kernel::default();
    let plane = Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(2., 0.5),
        &Extent2d::from_bounds(0., 0., 1., 4.)));
    let broader = Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.),
        &Extent2d::from_bounds(-5., -5., 8., 9.)));
    let placement = Axis2Placement::new(Vec3::new(1., -2., 0.5), Vec3::X, Vec3::Y);
    let mut cylinder = Cone::create_canonical(&k, &placement, 2., 2., 3., false, false)?;
    cylinder.adjust_step_uv_domain(&k, &Extent2d::from_bounds(0., 0., 90., 3.))?;
    let cylinder = Surface::from(cylinder);
    let mut cone = Cone::create_canonical(&k, &placement, 2., 1., 3., false, false)?;
    cone.adjust_step_uv_domain(&k, &Extent2d::from_bounds(0., 0., 90., 3.))?;
    let cone = Surface::from(cone);
    let sphere = Surface::from(Sphere::new(&k, Vec3::Z, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., -30., 90., 30.), 2.,
        SphereOptions { swap_uv: false, inside_out: false, circle_nurb: None })?);
    let torus = Surface::from(Torus::new(&k, Vec3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., 0., 90., 90.), 5., 1., TorusOptions::default())?);
    for (name, source, step_side, mode, distance) in [
        ("scaled-plane-high", &plane, BoxSide::UMax, Continuity::Tangent, 3.),
        ("scaled-plane-low", &plane, BoxSide::VMin, Continuity::Curvature, 1.),
        ("plane-trimmed", &broader, BoxSide::UMax, Continuity::Natural, 2.),
        ("cylinder-sweep", &cylinder, BoxSide::UMax, Continuity::Natural, 0.8),
        ("cylinder-height", &cylinder, BoxSide::VMin, Continuity::Tangent, 0.5),
        ("cone-slant", &cone, BoxSide::VMin, Continuity::Natural, 1.2),
        ("sphere-sweep", &sphere, BoxSide::UMin, Continuity::Natural, 1.),
        ("sphere-pole", &sphere, BoxSide::VMax, Continuity::Natural, 2. * PI / 3.),
        ("torus-sweep", &torus, BoxSide::UMax, Continuity::Natural, 1.),
        ("torus-tube", &torus, BoxSide::VMin, Continuity::Natural, FRAC_PI_2),
    ] {
        let domain = if name == "plane-trimmed" { Extent2d::from_bounds(0., 0., 1., 4.) }
            else { source.natural_uv_domain_with_nurb(&k)? };
        let side = nurbs_side(&k, source, &domain, step_side)?;
        let grown = source.extended_by_distance(&k, &domain, side, mode, distance)?.expect("an analytic extension");
        assert_eq!(std::mem::discriminant(source.kind()), std::mem::discriminant(grown.surface.kind()));
        assert_eq!(grown.source, 0.);
        assert_eq!(grown.extension, 0.);
        let uv = grown.surface.step_uv_domain_with_nurb(&k)?;
        let point = grown.surface.evaluate_step_point(&k, step_side.point(&uv, 0.5))?;
        let u = |a: f64| if matches!(source.kind(), SurfaceKind::Plane(_)) { a } else { a.to_radians() };
        let v = |a: f64| if matches!(source.kind(), SurfaceKind::Sphere(_) | SurfaceKind::Torus(_)) { a.to_radians() } else { a };
        print!("{name}");
        emit([u(uv.min().x), v(uv.min().y), u(uv.max().x), v(uv.max().y),
            grown.across.enclosure.lower, grown.across.enclosure.upper, point.x, point.y, point.z]);
        println!();
    }

    for (name, source, step_side, distance, refusal) in [
        ("past-pole", &sphere, BoxSide::VMax, 3., ExtendRefusal::PastPole),
        ("past-apex", &cone, BoxSide::VMax, 4., ExtendRefusal::PastApex),
        ("over-turn", &cylinder, BoxSide::UMax, 20., ExtendRefusal::OverATurn),
    ] {
        let domain = source.natural_uv_domain_with_nurb(&k)?;
        let side = nurbs_side(&k, source, &domain, step_side)?;
        match source.extended_by_distance(&k, &domain, side, Continuity::Natural, distance) {
            Err(SolidError::ExtendRefused { refusal: actual, distance: Some(limit), .. }) => {
                assert_eq!(actual, refusal);
                print!("{name}");
                emit([limit]);
                println!();
            }
            other => panic!("expected {name} refusal, got {other:?}"),
        }
    }

    let domain = cylinder.natural_uv_domain_with_nurb(&k)?;
    let side = nurbs_side(&k, &cylinder, &domain, BoxSide::UMax)?;
    let tangent = cylinder.extended_by_distance(&k, &domain, side, Continuity::Tangent, 0.7)?
        .expect("cylinder tangent extension");
    assert!(matches!(tangent.surface.kind(), SurfaceKind::BSpline(_)));
    emit_spline("cylinder-tangent", &k, tangent, side)?;

    let weight = FRAC_1_SQRT_2;
    let quarter = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        [[2., 0., 1.], [2., 2., weight], [0., 2., 1.]].into_iter().map(|[x, y, w]|
            vec![CPoint::new(w * x, w * y, 0., w), CPoint::new(w * x, w * y, w, w)]).collect(),
        2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, true));
    let offset = Surface::from(OffsetSurface::new(&k, 0.5, quarter, true, SS_UNKNOWN)?);
    let domain = offset.natural_uv_domain_with_nurb(&k)?;
    for (name, side, mode) in [
        ("offset-high", BoxSide::UMax, Continuity::Natural),
        ("offset-low", BoxSide::UMin, Continuity::Natural),
        ("offset-height", BoxSide::VMax, Continuity::Tangent),
    ] {
        let grown = offset.extended_by_distance(&k, &domain, side, mode, 1.)?.expect("offset of extended spline");
        assert!(matches!(grown.surface.kind(), SurfaceKind::OffsetSurface(_)));
        emit_spline(name, &k, grown, side)?;
    }
    Ok(())
}

fn nurbs_side(k: &Kernel, s: &Surface, domain: &Extent2d, step_side: BoxSide) -> Result<BoxSide> {
    let a = s.convert_uv_from_nurbs_to_step(k, domain.min())?;
    let b = s.convert_uv_from_nurbs_to_step(k, domain.max())?;
    let step = Extent2d::from_bounds(a.x.min(b.x), a.y.min(b.y), a.x.max(b.x), a.y.max(b.y));
    for side in BoxSide::ALL {
        let p = s.convert_uv_from_nurbs_to_step(k, side.point(domain, 0.))?;
        let q = s.convert_uv_from_nurbs_to_step(k, side.point(domain, 1.))?;
        let component = |v: Vec2| if step_side.is_u() { v.x } else { v.y };
        if [p, q].into_iter().all(|v| (component(v) - step_side.at(&step)).abs() < 1e-10) {
            return Ok(side);
        }
    }
    panic!("the requested STEP side must map to a NURBS side");
}

fn emit_spline(name: &str, k: &Kernel, grown: Extended, side: BoxSide) -> Result<()> {
    let domain = grown.surface.natural_uv_domain_with_nurb(k)?;
    let joint = side.point(&grown.dom, 0.5);
    let tip = side.point(&domain, 0.5);
    print!("{name}");
    emit([grown.across.enclosure.lower, grown.across.enclosure.upper]);
    for f in [0., 0.3, 0.7, 1.] {
        let point = grown.surface.evaluate_point(k, joint + (tip - joint) * f)?;
        emit([point.x, point.y, point.z]);
    }
    println!();
    Ok(())
}

fn emit<const N: usize>(values: [f64; N]) {
    for value in values {
        print!("\t{value:.17e}");
    }
}
