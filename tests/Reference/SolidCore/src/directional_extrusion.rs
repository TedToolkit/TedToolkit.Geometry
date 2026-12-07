use solidcore::{Kernel, Point3, Vec3};
use solidcore::curve::{composite_curve::OffsetCornerType, curve::Curve};
use solidcore::curve::ellipse::Ellipse;
use solidcore::geom::{axis2_placement::Axis2Placement, extent1d::Extent1d};
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::CPoint};
use solidcore::primitive::api_curves::create_line_segment;
use solidcore::query::api_queries::brep_bounding_box;
use solidcore::sweep::{api_brep::{TaperCornerRefusal, TaperExtrude}, extrude::{Draft, ExtrudeTolerances, extrude}};
use solidcore_ops::Body;
use solidcore_record::plane::Plane;
use std::error::Error;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    for (key, name) in [("xy", "XY"), ("xz", "xZ"), ("yz", "yZ"), ("top", "top"), ("front", "FrOnT"),
        ("right", "rIgHt"), ("unknown", "ZX"), ("spaced", " XZ"), ("empty", ""), ("unicode", "ＸＹ")] {
        let key = format!("sketch-plane-{key}");
        if let Some(plane) = Plane::named(name) {
            emit(&key, [1., plane.origin.x, plane.origin.y, plane.origin.z,
                plane.x.x, plane.x.y, plane.x.z, plane.y.x, plane.y.y, plane.y.z]);
        } else {
            emit(&key, [0.]);
        }
    }

    let mut k = Kernel::default();
    let p = [Point3::ZERO, Point3::new(2., 0., 0.), Point3::new(2., 2., 0.), Point3::new(0., 2., 0.)];
    let square = lines(&p)?;
    let reverse = lines(&[p[0], p[3], p[2], p[1]])?;
    let draft = Some(Draft { angle_deg: 10., corner: OffsetCornerType::LinearExtension });
    let tol = ExtrudeTolerances { loop_gap: 1e-6, parallel: 1e-9 };
    for (key, profile, axis, distance, options, cap) in [
        ("long-direction", &square[..], Vec3::new(0., 0., 7.), 3., None, true),
        ("oblique", &square[..], Vec3::new(3., 0., 4.), 5., None, true),
        ("draft-up", &square[..], Vec3::new(0., 0., 5.), 1., draft, true),
        ("draft-down", &square[..], Vec3::new(0., 0., -5.), 1., draft, true),
        ("draft-reversed", &reverse[..], Vec3::new(0., 0., 5.), 1., draft, true),
        ("draft-open", &square[..3], Vec3::Z, 1., draft, true),
        ("draft-across", &square[..], Vec3::new(0., 1e-3, 1.), 1., draft, true),
        ("draft-near-normal", &square[..], Vec3::new(0., 1e-6, 1.), 1., draft, true),
        ("zero-axis", &square[..], Vec3::ZERO, 1., None, true),
        ("zero-distance", &square[..], Vec3::Z, 0., None, true),
        ("negative-distance", &square[..], Vec3::Z, -1., None, true),
    ] {
        emit_extrusion(key, &mut k, profile, axis, distance, options, cap, &tol)?;
    }
    let cubic_points = [Point3::new(6.505, 14.3, 0.), Point3::new(6.5084, 14.2944, 0.),
        Point3::new(6.5134, 14.2944, 0.), Point3::new(6.53, 14.3, 0.)];
    let spline = crv_basic::Curve::new(cubic_points.map(CPoint::from_point).to_vec(), 3,
        vec![0., 0., 0., 0., 1., 1., 1., 1.])?;
    let short_cubic = [Curve::from(BSplineCurve::from_nurb(spline, 3, false)),
        Curve::from(create_line_segment(cubic_points[3], cubic_points[0])?)];
    emit_extrusion("short-cubic", &mut k, &short_cubic, Vec3::Z, 1., None, true, &tol)?;
    for (label, len) in [("tiny", 3e-5), ("short", 1.7e-4), ("small", 3.9e-4)] {
        let profile = lines(&[Point3::ZERO, Point3::new(10., 0., 0.), Point3::new(10., 10., 0.),
            Point3::new(len, 10., 0.), Point3::new(0., 10., 0.)])?;
        emit_extrusion(&format!("{label}-closed-strip"), &mut k, &profile, Vec3::Z, 1.2, None, false, &tol)?;
        emit_extrusion(&format!("{label}-open-strip"), &mut k, &profile[..4], Vec3::Z, 1.2, None, false, &tol)?;
    }
    draft_corners(&mut k, &tol)?;
    circular_draft_corners(&mut k, &tol)?;
    Ok(())
}

fn circular_draft_corners(k: &mut Kernel, tol: &ExtrudeTolerances) -> Result<(), Box<dyn Error>> {
    let p = Point3::new;
    let half = [
        Curve::from(create_line_segment(p(-20., 0., 0.), p(20., 0., 0.))?),
        draft_arc(k, Point3::ZERO, Vec3::X, 20., 180.)?,
    ];
    let bar = [
        Curve::from(create_line_segment(Point3::ZERO, p(40., 0., 0.))?),
        draft_arc(k, p(40., 8., 0.), -Vec3::Y, 8., 180.)?,
        Curve::from(create_line_segment(p(40., 16., 0.), p(0., 16., 0.))?),
        Curve::from(create_line_segment(p(0., 16., 0.), Point3::ZERO)?),
    ];
    let major = [
        draft_arc(k, Point3::ZERO, -Vec3::Y, 8., 240.)?,
        Curve::from(create_line_segment(p(-4. * 3.0_f64.sqrt(), 4., 0.), p(0., -8., 0.))?),
    ];
    let quarter = [
        Curve::from(create_line_segment(Point3::ZERO, p(10., 0., 0.))?),
        draft_arc(k, Point3::ZERO, Vec3::X, 10., 90.)?,
        Curve::from(create_line_segment(p(0., 10., 0.), Point3::ZERO)?),
    ];
    let sector = |sweep: f64| {
        let a = sweep.to_radians();
        let x = p(12., 0., 0.);
        let y = p(12. * a.cos(), 12. * a.sin(), 0.);
        Ok::<[Curve; 3], Box<dyn Error>>([
            Curve::from(create_line_segment(Point3::ZERO, x)?),
            draft_arc(k, Point3::ZERO, Vec3::X, 12., sweep)?,
            Curve::from(create_line_segment(y, Point3::ZERO)?),
        ])
    };
    let acute = sector(60.)?;
    let obtuse = sector(120.)?;
    let bevel = 10. / (1. + 2.0_f64.sqrt()) * (2. - 2.0_f64.sqrt());
    let clipped_quarter = [
        Curve::from(create_line_segment(p(bevel, 0., 0.), p(10., 0., 0.))?),
        draft_arc(k, Point3::ZERO, Vec3::X, 10., 90.)?,
        Curve::from(create_line_segment(p(0., 10., 0.), p(0., bevel, 0.))?),
        Curve::from(create_line_segment(p(0., bevel, 0.), p(bevel, 0., 0.))?),
    ];
    let extend = OffsetCornerType::CurveExtension;
    let tangent = OffsetCornerType::LinearExtension;
    k.fixes.keep_exact_pcurves = true;
    for (key, profile, axis, height, angle_deg, corner, cap) in [
        ("half-disc-extend", &half[..], Vec3::Z, 10., -3., extend, true),
        ("half-disc-tangent", &half[..], Vec3::Z, 10., -3., tangent, true),
        ("half-disc-inward", &half[..], Vec3::Z, 10., 10., tangent, true),
        ("half-disc-down", &half[..], -Vec3::Z, 10., -3., extend, true),
        ("half-disc-open", &half[..], Vec3::Z, 10., -3., extend, false),
        ("tangent-bar", &bar[..], Vec3::Z, 10., 5., extend, true),
        ("major-arc-20", &major[..], Vec3::Z, 10., 20., extend, true),
        ("major-arc-30", &major[..], Vec3::Z, 10., 30., extend, true),
        ("quarter-arc", &quarter[..], Vec3::Z, 3., 30., extend, true),
        ("quarter-apex-tangent", &quarter[..], Vec3::Z, 6., 45., tangent, true),
        ("quarter-apex-extend", &quarter[..], Vec3::Z, 6., 45., extend, true),
        ("quarter-apex-down", &quarter[..], -Vec3::Z, 6., 45., extend, true),
        ("quarter-apex-sheet", &quarter[..], Vec3::Z, 6., 45., extend, false),
        ("quarter-apex-at-far-end", &quarter[..], Vec3::Z, 10. / (1. + 2.0_f64.sqrt()), 45., tangent, true),
        ("acute-sector-apex", &acute[..], Vec3::Z, 6., 45., tangent, true),
        ("obtuse-sector-apex", &obtuse[..], Vec3::Z, 7., 45., extend, true),
        ("clipped-sector-apex", &clipped_quarter[..], Vec3::Z, 6., 45., extend, true),
        ("half-disc-apart", &half[..], Vec3::Z, 14., 45., tangent, true),
        ("circular-wall-closes", &half[..], Vec3::Z, 25., 45., extend, true),
    ] {
        emit_extrusion(key, k, profile, axis, height, Some(Draft { angle_deg, corner }), cap, tol)?;
    }
    Ok(())
}

fn draft_arc(k: &Kernel, center: Point3, x: Vec3, radius: f64, degrees: f64) -> Result<Curve, Box<dyn Error>> {
    let frame = Axis2Placement::new(center, x, Vec3::Z.cross(x));
    let interval = Extent1d::from_min_max(0., degrees);
    Ok(Curve::from(Ellipse::create_canonical_circle(k, &frame, radius, Some(&interval), None)?))
}

fn draft_corners(k: &mut Kernel, tol: &ExtrudeTolerances) -> Result<(), Box<dyn Error>> {
    let p = |x, y| Point3::new(x, y, 0.);
    let rectangle = |a, b| [p(0., 0.), p(a, 0.), p(a, b), p(0., b)];
    let rect = lines(&rectangle(20., 10.))?;
    let strip = lines(&rectangle(20., 2.))?;
    let sliver = lines(&rectangle(2. + 0.75e-5, 2.))?;
    let tiny_ridge = lines(&rectangle(2. + 1e-12, 2.))?;
    let explicit_ridge = lines(&rectangle(2. + 1e-3, 2.))?;
    let triangle = lines(&[p(0., 0.), p(4., 0.), p(0., 3.)])?;
    let wedge = lines(&[p(0., -2.), p(20., -0.01), p(20., 0.01), p(0., 2.)])?;
    let tangent = OffsetCornerType::LinearExtension;
    let extend = OffsetCornerType::CurveExtension;
    let lean = 0.12_f64;
    let leaning = lines(&rectangle(20., 10.).map(|q| Point3::new(q.x * lean.cos(), q.y, -q.x * lean.sin())))?;
    let mut freeform = rect.clone();
    let curved = [p(0., 0.), p(10., -0.5), p(20., 0.)].map(CPoint::from_point);
    let curve = crv_basic::Curve::new(curved.to_vec(), 2, vec![0., 0., 0., 1., 1., 1.])?;
    freeform[0] = Curve::from(BSplineCurve::from_nurb(curve, 3, false));
    let mut spline = rect.clone();
    let collinear = [p(0., 0.), p(4., 0.), p(20., 0.)].map(CPoint::from_point);
    let curve = crv_basic::Curve::new(collinear.to_vec(), 2, vec![2., 2., 2., 5., 5., 5.])?;
    spline[0] = Curve::from(BSplineCurve::from_nurb(curve, 3, false));
    for (key, profile, direction, height, angle_deg, corner, cap) in [
        ("tangent-outward", &rect, Vec3::Z, 10., -10., tangent, true),
        ("extend-outward", &rect, -Vec3::Z, 10., -10., extend, true),
        ("tangent-uncapped", &rect, Vec3::Z, 10., -10., tangent, false),
        ("extend-spline-line", &spline, Vec3::Z, 10., -10., extend, true),
        ("extend-lean", &leaning, Vec3::new(lean.sin(), 0., lean.cos()), 10., -5., extend, true),
        ("tangent-ridge", &strip, Vec3::Z, 10., 10., tangent, true),
        ("extend-apex", &triangle, Vec3::Z, 3., 45., extend, true),
        ("tangent-wedge", &wedge, Vec3::Z, 2., 5., tangent, true),
        ("extend-wedge", &wedge, Vec3::Z, 2., 5., extend, true),
        ("ridge-at-far-end", &strip, Vec3::Z, 10., 0.1_f64.atan().to_degrees(), tangent, true),
        ("sub-tolerance-ridge", &sliver, Vec3::Z, 10., 45., tangent, true),
        ("ridge-over-tolerance", &explicit_ridge, Vec3::Z, 10., 45., tangent, true),
        ("ridge-to-apex", &tiny_ridge, Vec3::Z, 10., 45., tangent, true),
        ("freeform-corner", &freeform, Vec3::Z, 10., -10., extend, true),
        ("chamfer-outward", &rect, Vec3::Z, 10., -10., OffsetCornerType::LinearChamfer, true),
    ] {
        emit_extrusion(key, k, profile, direction, height, Some(Draft { angle_deg, corner }), cap, tol)?;
    }
    Ok(())
}

fn lines(points: &[Point3]) -> Result<Vec<Curve>, Box<dyn Error>> {
    (0..points.len()).map(|i|
        Ok(Curve::from(create_line_segment(points[i], points[(i + 1) % points.len()])?))).collect()
}

#[allow(clippy::too_many_arguments)]
fn emit_extrusion(key: &str, k: &mut Kernel, curves: &[Curve], direction: Vec3, distance: f64,
    draft: Option<Draft>, cap: bool, tol: &ExtrudeTolerances) -> Result<(), Box<dyn Error>> {
    let key = format!("extrusion-{key}");
    let result = extrude(k, curves, direction, distance, draft, cap, tol);
    match result {
        Ok(TaperExtrude::Solid(brep)) => {
            let bounds = brep_bounding_box(k, &brep, true)?;
            let lo = bounds.min();
            let hi = bounds.max();
            let manifold = solidcore::topology::brep::p2::is_manifold_solid(&brep)?;
            let body = Body::from_kernel(brep);
            let (record, _) = body.to_record()?;
            emit(&key, [1., record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
                f64::from(u8::from(manifold)), lo.x, lo.y, lo.z, hi.x, hi.y, hi.z,
                if manifold { body.volume(1e-9)? } else { 0. }]);
        }
        Err(solidcore::SolidError::InvalidInput { operation, .. }) if operation == solidcore::sweep::extrude::OP =>
            emit(&key, [0.]),
        Ok(TaperExtrude::Refused(refused)) => {
            let reason = match refused.reason {
                TaperCornerRefusal::Apart => 1.,
                TaperCornerRefusal::NotExact => 2.,
                TaperCornerRefusal::WallCloses => 3.,
            };
            emit(&key, [-1., reason, refused.corner.x, refused.corner.y, refused.corner.z]);
        }
        Err(error) => return Err(format!("{key}: {error}").into()),
    }
    Ok(())
}

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
