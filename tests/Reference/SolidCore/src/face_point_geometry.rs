use solidcore::{
    Brep, Kernel,
    geom::{extent2d::Extent2d, tol::USE_DEFAULT},
    math::Point3,
    nurbs::b_spline_surface::BSplineSurface,
    primitive::api_primitives::{create_cylinder, create_plane, create_sphere},
    query::continuity::{FaceSide, Principal, point_side, principal_curvatures},
    surface::surface::Surface,
    topology::{FaceId, brep::{p3::new_brep, sheet::face_on}, face::p1::turn_over},
};
use solidcore_ops::{Body, continuity::principal_curvatures as record_curvatures};

pub(super) fn run() {
    let mut k = Kernel::default();
    plane(&mut k);
    saddle(&mut k);
    let sphere = create_sphere(&mut k, Point3::ZERO, 4.).unwrap();
    sample_nearest(&k, &sphere, "point-principal-sphere", Point3::new(3., 4., 5.));
    let sphere_face = sphere.face_list()[0];
    emit_principal("point-principal-pole", principal_curvatures(&k, &sphere, sphere_face, Point3::new(0., 0., 6.)).unwrap());
    emit_side("point-side-pole", &k, &sphere, sphere_face, Point3::new(0., 0., 6.), 1e-7);
    let cylinder = create_cylinder(&mut k, Point3::ZERO, 3., 10.).unwrap();
    sample_nearest(&k, &cylinder, "point-principal-cylinder", Point3::new(5., 2., 6.));
    portable(cylinder);
}

fn plane(k: &mut Kernel) {
    let mut body = create_plane(k, Point3::ZERO, 10., 10.).unwrap();
    let face = body.face_list()[0];
    for (name, point, tolerance) in [
        ("point-side-front", Point3::new(1., 1., 3.), 1e-9),
        ("point-side-back", Point3::new(1., 1., -3.), 1e-9),
        ("point-side-tolerance", Point3::new(1., 1., 0.125), 0.125),
        ("point-side-exterior", Point3::new(12., -2., 0.5), 1e-9),
        ("point-side-exterior-in-plane", Point3::new(12., -2., 0.), 0.),
    ] {
        emit_side(name, k, &body, face, point, tolerance);
    }
    emit_principal("point-principal-plane", principal_curvatures(k, &body, face, Point3::new(12., -2., 3.)).unwrap());
    turn_over(k, &mut body, face).unwrap();
    emit_side("point-side-turned-front", k, &body, face, Point3::new(1., 1., 3.), 1e-9);
    emit_side("point-side-turned-back", k, &body, face, Point3::new(1., 1., -3.), 1e-9);
    emit_side("point-side-turned-on", k, &body, face, Point3::new(1., 1., 0.), 0.);
    super::row("point-face-invalid", [
        point_side(k, &body, face, Point3::new(f64::NAN, 0., 0.), 1e-9).is_err(),
        point_side(k, &body, face, Point3::ZERO, -1.).is_err(),
        point_side(k, &body, face, Point3::ZERO, f64::INFINITY).is_err(),
        principal_curvatures(k, &body, face, Point3::new(f64::NAN, 0., 0.)).is_err(),
    ].map(flag));
}

fn saddle(k: &mut Kernel) {
    let surface = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(-1., -1., 1.), Point3::new(1., -1., -1.),
        Point3::new(-1., 1., -1.), Point3::new(1., 1., 1.),
    ).unwrap());
    let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let face = face_on(k, &mut body, surface, &domain).unwrap();
    let point = Point3::new(0.2, -0.35, 0.1);
    emit_principal("point-principal-saddle-center", principal_curvatures(k, &body, face, Point3::new(0., 0., 0.5)).unwrap());
    emit_principal("point-principal-saddle", principal_curvatures(k, &body, face, point).unwrap());
    emit_side("point-side-saddle", k, &body, face, point, 1e-9);
    turn_over(k, &mut body, face).unwrap();
    emit_principal("point-principal-saddle-turned", principal_curvatures(k, &body, face, point).unwrap());

    let spline = solidcore_record::brep::Surface::Spline {
        u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
        points: vec![vec![[-1., -1., 1.], [-1., 1., -1.]], vec![[1., -1., -1.], [1., 1., 1.]]],
    };
    let record = solidcore_convert::surface(&spline).unwrap();
    let (support, _) = solidcore::surface::from_parameters::from_parameters(k, &record, [[0., 1.], [0., 1.]]).unwrap();
    let trim = Extent2d::from_bounds(0.2, 0.3, 0.6, 0.7);
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let face = face_on(k, &mut body, support, &trim).unwrap();
    let point = Point3::new(0.8, 0.1, 0.1);
    emit_principal("point-principal-saddle-outside-trim", principal_curvatures(k, &body, face, point).unwrap());
    let (trimmed, _) = Body::from_kernel(body).to_record().unwrap();
    let principal = record_curvatures(&trimmed, &[[point.x, point.y, point.z]]).unwrap()[0].unwrap();
    emit_record("ops-principal-trimmed-saddle", principal);
}

fn sample_nearest(k: &Kernel, body: &Brep, name: &str, point: Point3) {
    let result = body.face_list().iter().filter_map(|&face| principal_curvatures(k, body, face, point).unwrap())
        .min_by(|a, b| a.point.distance(point).total_cmp(&b.point.distance(point)));
    emit_principal(name, result);
}

fn emit_side(name: &str, k: &Kernel, body: &Brep, face: FaceId, point: Point3, tol: f64) {
    let side = match point_side(k, body, face, point, tol).unwrap() {
        Some(FaceSide::Front) => 1., Some(FaceSide::Back) => -1., Some(FaceSide::On) => 0., None => 2.,
    };
    super::row(name, [side]);
}

fn emit_principal(name: &str, principal: Option<Principal>) {
    if let Some(p) = principal {
        super::row(name, [1., p.point.x, p.point.y, p.point.z, p.normal.x, p.normal.y, p.normal.z,
            p.k1, p.k2, p.gaussian, p.mean, p.d1.x, p.d1.y, p.d1.z, p.d2.x, p.d2.y, p.d2.z]);
    } else {
        super::row(name, [0.]);
    }
}

fn portable(cylinder: Brep) {
    let (record, _) = Body::from_kernel(cylinder).to_record().unwrap();
    let points = [[5., 2., 6.], [0.25, 0.5, 12.], [0.25, 0.5, -2.]];
    let result = record_curvatures(&record, &points).unwrap();
    for (name, principal) in ["ops-principal-wall", "ops-principal-top", "ops-principal-bottom"].into_iter().zip(result) {
        emit_record(name, principal.unwrap());
    }
    super::row("ops-principal-status", [
        record_curvatures(&record, &[]).unwrap().is_empty(),
        record_curvatures(&record, &[[f64::NAN, 0., 0.]]).is_err(),
        record_curvatures(&record, &[[1e9 + 1., 0., 0.]]).is_err(),
    ].map(flag));
}

fn emit_record(name: &str, p: solidcore_ops::continuity::Principal) {
    super::row(name, [p.k1, p.k2, p.gaussian, p.mean].into_iter().chain(p.d1).chain(p.d2));
}

fn flag(value: bool) -> f64 { f64::from(u8::from(value)) }
