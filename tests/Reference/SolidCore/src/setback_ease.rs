// Exercises SolidCore's exact ease_surface on shared rails and incompatible requests.
use crate::setback_corner::{box_round, emit_net};
use solidcore::{
    blend::blend_setback::{EaseRamp, ease_surface},
    geom::extent2d::Extent2d,
    math::{Point2, Point3},
    nurbs::{
        b_spline_curve::KnotType,
        b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType},
    },
};
use std::error::Error;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (name, ramps) in [
        ("falling", &[(10., 6.)][..]),
        ("rising", &[(8., 14.)][..]),
        ("both", &[(8., 6.), (13., 16.)][..]),
        ("swapped", &[(10., 6.)][..]),
        ("polynomial", &[(9., 14.)][..]),
        ("empty", &[][..]),
    ] {
        let mut source = if name == "polynomial" { polynomial(0.3)? } else { box_round(0, 1, false, false)? };
        let mut target = if name == "polynomial" { polynomial(1.3)? } else { box_round(0, 2, false, false)? };
        if name == "both" || name == "swapped" {
            target.degree_elevate(SurfParamType::U, 2)?;
            source.insert_one_knot(9., 1, SurfParamType::U)?;
            target.insert_one_knot(12., 1, SurfParamType::U)?;
            target.insert_one_knot(0.37, 2, SurfParamType::V)?;
        }
        let mut along = SurfParamType::U;
        if name == "swapped" {
            target.reverse(SurfParamType::V)?;
            target.reparameterize(&Extent2d::from_points(Point2::new(6., -2.), Point2::new(16., 3.)))?;
            source.swap_uv()?;
            target.swap_uv()?;
            along = SurfParamType::V;
        }
        emit_net(&format!("{name}-source"), &source)?;
        emit_net(&format!("{name}-target"), &target)?;
        let ramps: Vec<_> = ramps.iter().map(|&(from, to)| EaseRamp { from, to }).collect();
        emit_net(&format!("{name}-result"), &ease_surface(&source, &target, along, &ramps)?)?;
    }

    let source = box_round(0, 1, false, false)?;
    let target = box_round(0, 2, false, false)?;
    let mut mismatch = target.clone();
    mismatch.reparameterize(&Extent2d::from_points(Point2::new(6., 0.), Point2::new(17., 1.)))?;
    for (name, to, ramps) in [
        ("outside", &target, &[(11., 5.)][..]),
        ("overlap", &target, &[(7., 11.), (9., 15.)][..]),
        ("full-weight-conflict", &target, &[(7., 11.), (12., 15.)][..]),
        ("domain-mismatch", &mismatch, &[(11., 6.)][..]),
    ] {
        let ramps: Vec<_> = ramps.iter().map(|&(from, to)| EaseRamp { from, to }).collect();
        if ease_surface(&source, to, SurfParamType::U, &ramps).is_ok() {
            return Err(format!("{name}: invalid ease was accepted").into());
        }
        println!("{name}\t0");
    }
    Ok(())
}

fn polynomial(height: f64) -> Result<BSplineSurface, Box<dyn Error>> {
    let mut points = Vec::new();
    for u in [6., 16.] {
        points.extend([Point3::new(u, 0., 0.), Point3::new(u, 1., height), Point3::new(u, 2., 0.)]);
    }
    Ok(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1, v_degree: 2, control_points: &points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[2, 2], v_multiplicities: &[3, 3], u_knots: &[6., 16.],
        v_knots: &[0., 1.], knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?)
}
