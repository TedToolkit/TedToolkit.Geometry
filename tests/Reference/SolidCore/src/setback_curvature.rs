// Replays the certified curvature regressions in the pinned blend_setback/curved.rs.
use crate::setback_corner::{box_round, emit_net};
use solidcore::{
    Kernel,
    blend::blend_setback::{Face, FaceKind, Fill, Round, containment, no_more_concave, round_end_curvature},
    math::{Point3, Vec3},
    nurbs::{
        b_spline_curve::KnotType,
        b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType},
    },
    surface::surface::Surface,
};
use std::error::Error;
use std::f64::consts::FRAC_PI_8;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|err| err.to_string()))?
        .join().map_err(|_| "curvature probe panicked")??;
    Ok(())
}

fn observe() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let c45 = 0.5_f64.sqrt();
    let into = Vec3::new(c45, c45, 0.);
    let bore = Face { kind: FaceKind::Cylinder, radius: 5., side: -1., ..Face::default() };
    let cavity = Face { kind: FaceKind::Sphere, ..bore };
    let cone = Face { kind: FaceKind::Cone, radius: 4., slope: 1., ..bore };
    let k_cone = -1. / (4. * 2_f64.sqrt());
    for (name, face, rows, minimum, tighter) in [
        ("bore", bore, vec![[5., 0., 1.], [5., 4., 1.]], -0.2, -0.1),
        ("cavity", cavity, vec![[5., 0., 1.], [5., 5. * FRAC_PI_8.tan(), FRAC_PI_8.cos()],
            [5. * c45, 5. * c45, 1.]], -0.2, -0.1),
        ("cone", cone, vec![[4., 0., 1.], [7., 3., 1.]], k_cone, 0.9 * k_cone),
    ] {
        let patch = swept(&rows)?;
        let result = no_more_concave(&patch, &face, &face, into, minimum)?;
        let refuses = no_more_concave(&patch, &face, &face, into, tighter)?;
        if result != Some(true) || refuses != Some(false) {
            return Err(format!("{name}: unexpected certificate {result:?}, {refuses:?}").into());
        }
        emit_net(&format!("{name}-patch"), &patch)?;
        println!("{name}-certificate\t{minimum:.17e}\t{tighter:.17e}\t1\t0");
        let on_support = Fill { patches: vec![patch.clone()], face: vec![0], ..Fill::default() };
        let outside = containment(&k, &on_support, &[face], true, 1e-9)?;
        let inside = containment(&k, &on_support, &[face], false, 1e-9)?;
        if outside != 0. || inside != 0. {
            return Err(format!("{name}: a patch on its support failed containment").into());
        }
        println!("{name}-containment\t{outside}\t{inside}");
        if name == "bore" {
            for invalid in [0., 0.1, f64::NAN] {
                if no_more_concave(&patch, &face, &face, into, invalid).is_ok() {
                    return Err("invalid curvature bound accepted".into());
                }
            }
            let mut multispan = patch;
            multispan.insert_one_knot(0.35, 1, SurfParamType::U)?;
            if no_more_concave(&multispan, &face, &face, into, minimum).is_ok() {
                return Err("multispan patch accepted".into());
            }
            println!("invalid-certificate\t0\t0\t0\t0");
        }
    }
    observe_containment(&k, bore)?;

    let plane = Face::plane(Point3::ZERO, Vec3::Z);
    let opposite = Face::plane(Point3::ZERO, -Vec3::Z);
    let flat = BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1, v_degree: 1, control_points: &[Point3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y],
        form: BSplineSurfaceForm::Unspecified, u_multiplicities: &[2, 2],
        v_multiplicities: &[2, 2], u_knots: &[0., 1.], v_knots: &[0., 1.],
        knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
    })?;
    if no_more_concave(&flat, &plane, &plane, Vec3::Z, -0.1)? != Some(true) ||
       no_more_concave(&flat, &plane, &opposite, Vec3::X, -0.1)?.is_some() {
        return Err("unexpected planar certificate or nonorientable normal field".into());
    }
    emit_net("flat-patch", &flat)?;
    println!("flat-certificate\t1\t-1");

    let torus = swept(&[[10. - 2. * c45, -2. * c45, 1.], [10. - 2. * 2_f64.sqrt(), 0., c45],
        [10. - 2. * c45, 2. * c45, 1.]])?;
    for (name, form, end, direction, wanted) in [
        ("torus-in", torus.clone(), 0., Vec3::X, Some(-0.125)),
        ("torus-out", torus.clone(), 0., -Vec3::X, Some(-0.5)),
        ("torus-cross", torus, 0., Vec3::Z, None),
        ("straight-in", box_round(0, 1, false, false)?, 6., Vec3::Y + Vec3::Z, Some(0.)),
        ("straight-out", box_round(0, 1, false, false)?, 6., -Vec3::Y - Vec3::Z, Some(-0.5)),
        ("noncircular", box_round(0, 2, false, false)?, 6., Vec3::Y + Vec3::Z, None),
    ] {
        emit_net(&format!("{name}-round"), &form)?;
        let surface = Surface::from(form);
        let round = Round { surface: &surface, along: SurfParamType::U, end, corner_above: false };
        let result = round_end_curvature(&k, &round, direction);
        match (wanted, result) {
            (Some(expected), Ok(actual)) if (expected - actual).abs() <= 1e-11 => {
                println!("{name}-bound\t1\t{end:.17e}\t{actual:.17e}");
            }
            (None, Err(_)) => println!("{name}-bound\t0\t{end:.17e}\t0"),
            (_, other) => return Err(format!("{name}: unexpected round bound {other:?}").into()),
        }
    }
    Ok(())
}

fn observe_containment(kernel: &Kernel, bore: Face) -> Result<(), Box<dyn Error>> {
    for (name, middle, end, convex, claims_bore, accepted) in [
        ("leaves-bore", 5., 5.5, true, true, true),
        ("crosses-bore", 5., 4.5, true, true, false),
        ("kept-inside", 5., 4.5, false, true, true),
        ("missing-tangency", 5.15, 5.5, true, true, false),
        ("unclaimed-boundary", 5.15, 5.5, true, false, true),
    ] {
        let patch = swept(&[[5., 0., 1.], [middle, 1., 1.], [end, 2., 1.]])?;
        emit_net(&format!("{name}-patch"), &patch)?;
        let fill = Fill { patches: vec![patch], face: if claims_bore { vec![0] } else { vec![] }, ..Fill::default() };
        let result = containment(kernel, &fill, &[bore], convex, 1e-9)?;
        if accepted && result != 0. || !accepted && result != f64::INFINITY {
            return Err(format!("{name}: unexpected containment result {result}").into());
        }
        println!("{name}-containment\t{}\t{}\t{}", u8::from(accepted), u8::from(convex), u8::from(claims_bore));
    }
    let first = swept(&[[5., 0., 1.], [5., 2., 1.], [5.5, 2., 1.]])?;
    let mut last = first.clone();
    last.reverse(SurfParamType::V)?;
    let plane = Face::plane(Point3::new(0., 0., 2.), Vec3::Z);
    let fill = Fill { patches: vec![first, last], face: vec![0, 1], ..Fill::default() };
    if containment(kernel, &fill, &[bore, plane], true, 1e-9)? != 0. {
        return Err("the two contact sides of the patch were refused".into());
    }
    let into = Vec3::new(1., 1., -1.);
    let allowed = no_more_concave(&fill.patches[0], &bore, &plane, into, -5.)?;
    let refused = no_more_concave(&fill.patches[0], &bore, &plane, into, -0.1)?;
    if allowed != Some(true) || refused != Some(false) {
        return Err(format!("unexpected cylinder and plane curvature field {allowed:?}, {refused:?}").into());
    }
    emit_net("two-sides-patch", &fill.patches[0])?;
    emit_net("two-sides-reversed", &fill.patches[1])?;
    println!("two-sides-containment\t1");
    println!("two-sides-curvature\t-5\t-0.1\t1\t0");
    Ok(())
}

fn swept(rows: &[[f64; 3]]) -> Result<BSplineSurface, Box<dyn Error>> {
    let c45 = 0.5_f64.sqrt();
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for (x, y, w) in [(1., 0., 1.), (1., 1., c45), (0., 1., 1.)] {
        for &[rho, z, weight] in rows {
            points.push(Point3::new(rho * x, rho * y, z));
            weights.push(w * weight);
        }
    }
    Ok(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 2, v_degree: rows.len() - 1, control_points: &points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[3, 3], v_multiplicities: &[rows.len(); 2], u_knots: &[0., 1.],
        v_knots: &[0., 1.], knot_type: KnotType::Unspecified, weights: Some(&weights), uv_domain: None,
    })?)
}
