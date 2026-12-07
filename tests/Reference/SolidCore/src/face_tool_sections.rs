use solidcore::{
    Brep, FaceId, Kernel, Point2, Point3, Vec3,
    geom::{extent2d::Extent2d, tol::USE_DEFAULT, vector2d::Vec2},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
        crv_basic, math::CPoint},
    primitive::api_primitives::create_plane,
    query::face_surface_intersect,
    surface::{plane::Plane, surface::Surface},
    topology::{brep::{p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}, sheet::face_on},
        brep_cache::{CacheObject, arena_identity}},
};

pub(super) fn run() {
    let mut k = Kernel::default();
    for (name, low, high) in [("affine", -1., 5.), ("short", 0.5, 2.5), ("away", 7., 8.)] {
        let mut body = create_plane(&mut k, Point3::ZERO, 6., 4.).unwrap();
        let face = body.face_list()[0];
        let domain = Extent2d::from_bounds(low, -1., high, 1.);
        let tool = Surface::from(Plane::new(Point3::new(3., 0., 0.), Vec3::Y, Vec3::Z, Vec2::new(1., 1.), &domain));
        capture(name, &k, &mut body, face, &tool, &domain);
    }

    let (mut body, face) = holed_spline(&mut k);
    let domain = Extent2d::from_bounds(-1., -1., 5., 1.);
    let tool = Surface::from(Plane::new(Point3::new(3., 0., 0.), Vec3::Y, Vec3::Z, Vec2::new(1., 1.), &domain));
    capture("hole", &k, &mut body, face, &tool, &domain);
    let edge_uses: Vec<_> = body.edgeuses().ids().collect();
    for id in edge_uses {
        body.edgeuse_mut(id).unwrap().uv_trim_curve = None;
    }
    capture("recovered", &k, &mut body, face, &tool, &domain);
    assert!(body.edgeuses().iter().any(|(_, use_)| use_.uv_trim_curve.is_some()));

    let tool = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(3., 0., -1.), Point3::new(3., 4., -1.),
        Point3::new(3., 0., 1.), Point3::new(3., 4., 1.),
    ).unwrap());
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    capture("spline-tool", &k, &mut body, face, &tool, &unit);

    let saddle = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(-1., -1., 1.), Point3::new(1., -1., -1.),
        Point3::new(-1., 1., -1.), Point3::new(1., 1., 1.),
    ).unwrap());
    let mut body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let face = face_on(&mut k, &mut body, saddle, &unit).unwrap();
    let domain = Extent2d::from_bounds(-2., -2., 2., 2.);
    for (name, height) in [("saddle", 0.5), ("corner-contact", 1.)] {
        let tool = Surface::from(Plane::new(Point3::new(0., 0., height), Vec3::X, Vec3::Y, Vec2::new(1., 1.), &domain));
        capture(name, &k, &mut body, face, &tool, &domain);
    }
    let tool = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(-1., -1., -1.3), Point3::new(1., -1., -1.3),
        Point3::new(-1., 1., -1.3), Point3::new(1., 1., 2.7),
    ).unwrap());
    capture("two-saddles", &k, &mut body, face, &tool, &unit);
}

pub(super) fn holed_spline(k: &mut Kernel) -> (Brep, FaceId) {
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let mut state = ArenaNotifyState::new(&body);
    let surface = Surface::from(BSplineSurface::create_bilinear_surface(
        Vec3::ZERO, Point3::new(6., 0., 0.), Point3::new(0., 4., 0.), Point3::new(6., 4., 0.),
    ).unwrap());
    let bounds = Extent2d::from_bounds(0., 0., 1., 1.);
    let mut spatial = Vec::new();
    let mut parameters = Vec::new();
    for corners in [[[0., 0.], [6., 0.], [6., 4.], [0., 4.]], [[2., 1.], [2., 3.], [4., 3.], [4., 1.]]] {
        for i in 0..4 {
            let pair = [corners[i], corners[(i + 1) % 4]];
            spatial.push(Some(line(pair, [1., 1.], 3)));
            parameters.push(line(pair, [6., 4.], 2));
        }
    }
    let region = body.infinite_region();
    let input = FaceCurvesInput { loops: vec![4, 4], curves_3d: Some(spatial), uv_curves: Some(parameters),
        orientations: vec![OrientType::Same; 8], loop_points: vec![] };
    let face = make_face_with_curves(k, &mut body, region, input, surface, &bounds, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
    (body, face)
}

fn line(points: [[f64; 2]; 2], scale: [f64; 2], dimension: u64) -> solidcore::curve::curve::Curve {
    let controls = points.into_iter().map(|[x, y]| CPoint::weighted(Point3::new(x / scale[0], y / scale[1], 0.), 1.)).collect();
    let net = crv_basic::Curve::new(controls, 1, vec![0., 0., 1., 1.]).unwrap();
    solidcore::curve::curve::Curve::from(BSplineCurve::from_nurb(net, dimension, false))
}

fn capture(name: &str, k: &Kernel, body: &mut Brep, face: FaceId, tool: &Surface, domain: &Extent2d) {
    let hit = face_surface_intersect(k, body, face, tool, domain, Some(1e-6)).unwrap_or_else(|e| panic!("{name}: {e}"));
    let surface = body.face(face).unwrap().surface.as_ref().unwrap();
    let mut row = vec![hit.curves_3d.len() as f64];
    for (i, curve) in hit.curves_3d.iter().enumerate() {
        let interval = curve.natural_interval();
        let mut witness_error: f64 = 0.;
        for fraction in [0., 0.25, 0.5, 0.75, 1.] {
            let point = curve.evaluate_point(k, interval.evaluate(fraction)).unwrap();
            row.extend([point.x, point.y, point.z]);
            for (pcurve, support) in [(&hit.surface1_uv_curves[i], surface), (&hit.surface2_uv_curves[i], tool)] {
                if let Some(pcurve) = pcurve {
                    let parameters = pcurve.evaluate_point(k, pcurve.natural_interval().evaluate(fraction)).unwrap();
                    let lift = support.evaluate_point(k, Point2::new(parameters.x, parameters.y)).unwrap();
                    witness_error = witness_error.max(lift.distance(point));
                }
            }
        }
        row.extend([f64::from(hit.surface1_uv_curves[i].is_some()), f64::from(hit.surface2_uv_curves[i].is_some()), witness_error]);
    }
    super::row(&format!("face-tool-{name}"), row);
}
