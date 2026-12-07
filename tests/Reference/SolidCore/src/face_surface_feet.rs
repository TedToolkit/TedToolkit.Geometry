use solidcore::{
    Brep, FaceId, Kernel, Point2, Point3,
    geom::{extent2d::Extent2d, tol::USE_DEFAULT},
    nurbs::b_spline_surface::BSplineSurface,
    primitive::api_primitives::{create_cone, create_cylinder, create_plane, create_sphere, create_torus},
    query::{face_surface_feet, r#loop::contains_uv_point},
    surface::surface::{Surface, SurfaceKind},
    topology::{brep::{p3::new_brep, sheet::face_on}, edge},
};
use solidcore_ops::Body;

pub(super) fn run() {
    let mut k = Kernel::default();
    let plane = create_plane(&mut k, Point3::ZERO, 2., 3.).unwrap();
    let plane_face = plane.face_list()[0];
    capture("plane", &k, &plane, plane_face, &[[3., -4., 2.], [0.4, 0.6, -1.]], true);

    let spline = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::ZERO, Point3::new(2., 0., 0.), Point3::new(0., 3., 0.), Point3::new(2., 3., 0.),
    ).unwrap());
    let mut spline_body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let trim = Extent2d::from_bounds(0.2, 0.25, 0.6, 0.7);
    let face = face_on(&mut k, &mut spline_body, spline, &trim).unwrap();
    spline_body.face_mut(face).unwrap().tolerance = 1e-5;
    capture("spline", &k, &spline_body, face,
        &[[1.5, 0.75, 2.], [2., 1.5, 2.], [2.000003, 1.5, 2.], [2.1, 1.5, 2.]], true);
    let saddle = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::new(-1., -1., 1.), Point3::new(1., -1., -1.),
        Point3::new(-1., 1., -1.), Point3::new(1., 1., 1.),
    ).unwrap());
    let mut saddle_body = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let face = face_on(&mut k, &mut saddle_body, saddle, &trim).unwrap();
    capture("saddle", &k, &saddle_body, face, &[[0.394, 0.292, 0.14]], false);

    let cylinder = create_cylinder(&mut k, Point3::ZERO, 3., 5.).unwrap();
    let wall = analytic_face(&cylinder, |kind| matches!(kind, SurfaceKind::Cone(_)));
    capture("cylinder", &k, &cylinder, wall, &[[0., -5., 12.], [4., 0., -3.]], true);
    let cone = create_cone(&mut k, Point3::ZERO, 4., 2., 6.).unwrap();
    let wall = analytic_face(&cone, |kind| matches!(kind, SurfaceKind::Cone(_)));
    capture("cone", &k, &cone, wall, &[[2., 0., 8.], [-7., 0., -2.], [0., 0., 12.], [0., 0., 13.]], false);

    let mut sphere = create_sphere(&mut k, Point3::ZERO, 2.).unwrap();
    let round = sphere.face_list()[0];
    capture("sphere", &k, &sphere, round, &[[0., 0., 5.], [-3., 4., 0.]], false);
    poles(&k, &mut sphere, round);
    let torus = create_torus(&mut k, Point3::ZERO, 5., 2.).unwrap();
    let round = analytic_face(&torus, |kind| matches!(kind, SurfaceKind::Torus(_)));
    capture("torus", &k, &torus, round, &[[0., -8., 3.], [2., 0., -2.]], false);
}

fn analytic_face(body: &Brep, select: impl Fn(&SurfaceKind) -> bool) -> FaceId {
    body.face_list().iter().copied().find(|&id| {
        body.face(id).unwrap().surface.as_ref().is_some_and(|surface| select(surface.kind()))
    }).unwrap()
}

fn capture(name: &str, k: &Kernel, body: &Brep, face: FaceId, points: &[[f64; 3]], portable: bool) {
    let targets = points.iter().copied().map(Point3::from_array).collect::<Vec<_>>();
    let feet = face_surface_feet(k, body, face, &targets).unwrap_or_else(|error| panic!("{name}: {error}"));
    super::row(&format!("surface-feet-{name}"), feet.into_iter().flat_map(|foot| {
        foot.map_or([0.; 7], |f| [1., f.uv.x, f.uv.y, f.point.x, f.point.y, f.point.z, f.distance])
    }));
    if portable {
        let ops = Body::from_kernel(body.clone_standing_for_self().unwrap());
        let (_, order) = ops.to_record().unwrap();
        let id = order.record_faces()[&face];
        let gaps = ops.face_surface_gaps(&order, id as usize, points).unwrap();
        super::row(&format!("ops-surface-gaps-{name}"), gaps.into_iter().flat_map(|gap| {
            gap.map_or([0., 0.], |distance| [1., distance])
        }));
    }
}

fn poles(k: &Kernel, body: &mut Brep, face: FaceId) {
    let surface = body.face(face).unwrap().surface.clone().unwrap();
    let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
    let lp = body.face(face).unwrap().loops[0];
    for (u, v, other_u, other_v) in [(0., 0.37, 0., 0.83), (0.37, 0., 0.83, 0.),
        (1., 0.37, 1., 0.83), (0.37, 1., 0.83, 1.)] {
        let uv = domain.evaluate(u, v);
        let point = surface.evaluate_point(k, uv).unwrap();
        let along = surface.evaluate_point(k, domain.evaluate(other_u, other_v)).unwrap();
        if point.distance(along) > 1e-10 {
            continue;
        }
        let result = contains_uv_point(k, body, lp, None, Point2::new(uv.x, uv.y), 0.).unwrap();
        let witness = result.on_edge.map(|id| {
            edge::curve(body, id).unwrap().unwrap().evaluate_point(k, result.edge_param).unwrap()
        }).unwrap_or(Point3::ZERO);
        let side = if point.z < 0. { "south" } else { "north" };
        super::row(&format!("loop-pole-{side}"), [
            result.containment.code() as f64, f64::from(result.on_edge.is_some()), witness.x, witness.y, witness.z,
        ]);
    }
}
