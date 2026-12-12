//! Replays the modeled spans on both sides of the current angular coincidence band.

use solidcore::{
    Brep, EdgeId, FaceId, Kernel, Point3, Vec3,
    curve::curve::Curve,
    geom::{extent1d::Extent1d, extent2d::Extent2d, tol::USE_DEFAULT, vector2d::Vec2},
    nurbs::{
        b_spline_curve::BSplineCurve, b_spline_surface_n_lib::p2::OrientType,
        crv_basic, math::{CPoint, NOW},
    },
    query::{api_queries::{edge_closest_point, get_edges}, face::p1::faces_on_other_surfaces},
    surface::{plane::Plane, surface::Surface},
    topology::{
        brep::{p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}},
        brep_cache::{CacheObject, arena_identity},
    },
};

fn main() {
    for (prefix, band) in [("", 2e-5), ("angular-", 1e-5)] {
        let k = &mut Kernel::default();
        let h = 10.0;
        for (name, ratio) in [("asymmetric-over", 1.005), ("asymmetric-within", 0.99)] {
            let points = vec![
                CPoint::new(0., 0., 0., NOW),
                CPoint::new(2. / 3., 0., 0., NOW),
                CPoint::new(4. / 3., 2.25 * h, 0., NOW),
                CPoint::new(2., 0., 0., NOW),
            ];
            let curve = spline(points, 3, vec![0., 0., 0., 0., 1., 1., 1., 1.], 3);
            observe(k, prefix, name, Point3::ZERO, Vec3::X, Vec3::Y, 2., ratio * band / h, curve, 1.);
        }

        let r = 50.;
        let w = std::f64::consts::FRAC_1_SQRT_2;
        for (name, ratio, end) in [
            ("rational-over", 1.005, 1.),
            ("rational-within", 0.99, 1.),
            ("rational-trimmed", 1.005, 0.25),
        ] {
            let points = vec![
                CPoint::new(r, 0., 0., 1.),
                CPoint::new(r * w, r * w, 0., w),
                CPoint::new(0., r, 0., 1.),
            ];
            let curve = spline(points, 2, vec![0., 0., 0., 1., 1., 1.], 3);
            observe(
                k, prefix, name, Point3::new(r, 0., 0.), Vec3::new(-w, w, 0.),
                Vec3::new(-w, -w, 0.), r / w, ratio * band / (r * (1. - w)), curve, end,
            );
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn observe(
    k: &mut Kernel, prefix: &str, name: &str, origin: Point3, u: Vec3, v: Vec3,
    width: f64, sine: f64, curve: Curve, end: f64,
) {
    let (mut body, face) = sheet_in_chart(k, origin, u, v, width);
    let joint = pick(k, &body, origin + 0.5 * width * u);
    let edge = body.edge_mut(joint).unwrap();
    edge.curve = Some(curve);
    edge.interval = Extent1d::from_min_max(0., end);

    let other_v = (1. - sine * sine).sqrt() * v + sine * Vec3::Z;
    let (other, other_face) = sheet_in_chart(k, origin, u, other_v, width);
    let answer = faces_on_other_surfaces(k, &body, face, &other, other_face).unwrap();
    println!("plane-gap-{prefix}{name}\t{}", u8::from(answer));
}

fn sheet_in_chart(k: &mut Kernel, origin: Point3, u: Vec3, ray: Vec3, width: f64) -> (Brep, FaceId) {
    let height = 0.1;
    let v = ray.unitize().unwrap();
    let limits = Extent2d::from_bounds(0., 0., width, height);
    let surface = Surface::from(Plane::new(origin, u, v, Vec2::new(1., 1.), &limits));
    let corners = [[0., 0.], [width, 0.], [width, height], [0., height]];
    let mut spatial = Vec::new();
    let mut uv = Vec::new();
    for i in 0..corners.len() {
        let [a, b] = [corners[i], corners[(i + 1) % corners.len()]];
        let point = |[t, w]: [f64; 2]| origin + t * u + w * v;
        spatial.push(Some(line([point(a), point(b)], 3)));
        uv.push(line([Point3::new(a[0], a[1], 0.), Point3::new(b[0], b[1], 0.)], 2));
    }

    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let region = body.infinite_region();
    let mut state = ArenaNotifyState::new(&body);
    let input = FaceCurvesInput {
        loops: vec![4],
        curves_3d: Some(spatial),
        uv_curves: Some(uv),
        orientations: vec![OrientType::Same; 4],
        loop_points: vec![],
    };
    let face = make_face_with_curves(
        k, &mut body, region, input, surface, &limits, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None),
    ).unwrap().face.unwrap();
    (body, face)
}

fn line(points: [Point3; 2], dimension: u64) -> Curve {
    let controls = points.into_iter().map(|p| CPoint::weighted(p, NOW)).collect();
    spline(controls, 1, vec![2., 2., 8., 8.], dimension)
}

fn spline(points: Vec<CPoint>, degree: usize, knots: Vec<f64>, dimension: u64) -> Curve {
    let net = crv_basic::Curve::new(points, degree, knots).unwrap();
    Curve::from(BSplineCurve::from_nurb(net, dimension, false))
}

fn pick(k: &Kernel, body: &Brep, point: Point3) -> EdgeId {
    get_edges(body).unwrap().into_iter().filter_map(|edge| {
        edge_closest_point(k, body, edge, point).ok()
            .map(|contact| (contact.closest.distance, edge))
    }).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1
}
