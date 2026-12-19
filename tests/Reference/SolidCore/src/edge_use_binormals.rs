use solidcore::{
    Brep, FaceId, Kernel, Point3,
    curve::curve::Curve,
    geom::{extent2d::Extent2d, tol::USE_DEFAULT, vector2d::Vec2},
    math::Vec3,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
        crv_basic, math::{CPoint, NOW}, srf_basic},
    primitive::api_primitives::create_sphere,
    surface::{plane::Plane, surface::Surface},
    topology::{EdgeuseId, brep::{p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}},
        brep_cache::{CacheObject, arena_identity}, edgeuse::{p1 as eu, p3::{BinormalOptions, BinormalUv, evaluate_binormal_uv}},
        face::p2::faceuses},
};

#[path = "surface_gap_samples.rs"]
mod surface_gap_samples;
#[path = "radial_sector_classes.rs"]
mod radial_sector_classes;
#[path = "analytic_surface_comparison.rs"]
mod analytic_surface_comparison;

pub(super) fn capture(k: &mut Kernel) {
    parameter_directions(k);
    for degree in [1, 2, 3] {
        let (mut body, face) = rectangle(k, degree);
        let options = BinormalOptions { want_uv_vector: true };
        let forward = bottom(k, &body, face, OrientType::Same);
        let edge = body.edgeuse(forward).unwrap().edge.unwrap();
        let range = body.edge(edge).unwrap().interval;
        if degree == 1 {
            let backward = bottom(k, &body, face, OrientType::Opposite);
            for (name, use_, parameter) in [("forward", forward, range.evaluate(0.25)),
                ("reversed", backward, range.evaluate(0.25)), ("clamped", forward, range.min() - range.length())] {
                emit(name, evaluate_binormal_uv(k, &mut body, use_, parameter, false, &options).unwrap());
            }
            eu::delete_uv_trim_curve(&mut body, forward).unwrap();
            assert!(eu::uv_trim_curve(&body, forward).unwrap().0.is_none());
            emit("missing-project", evaluate_binormal_uv(k, &mut body, forward, range.evaluate(0.25), true, &options).unwrap());
            eu::delete_uv_trim_curve(&mut body, forward).unwrap();
            assert!(eu::uv_trim_curve(&body, forward).unwrap().0.is_none());
            emit("missing-recover", evaluate_binormal_uv(k, &mut body, forward, range.evaluate(0.25), false, &options).unwrap());
            assert!(eu::uv_trim_curve(&body, forward).unwrap().0.is_some());
        } else {
            let name = if degree == 2 { "stationary-quadratic" } else { "stationary-cubic" };
            emit(name, evaluate_binormal_uv(k, &mut body, forward, range.min(), false, &options).unwrap());
        }
    }

    let mut sphere = create_sphere(k, Point3::ZERO, 2.).unwrap();
    let face = sphere.face_list()[0];
    let occurrences = uses(&sphere, face, OrientType::Same);
    let mut at_middle = Vec::new();
    let mut at_pole = Vec::new();
    for use_ in occurrences {
        let edge = sphere.edgeuse(use_).unwrap().edge.unwrap();
        let range = sphere.edge(edge).unwrap().interval;
        let options = BinormalOptions { want_uv_vector: false };
        at_middle.push(evaluate_binormal_uv(k, &mut sphere, use_, range.mid(), false, &options).unwrap());
        at_pole.push(evaluate_binormal_uv(k, &mut sphere, use_, range.min(), false, &options).unwrap());
    }
    for (prefix, mut rows) in [("sphere-seam", at_middle), ("sphere-pole", at_pole)] {
        rows.sort_by(|a, b| a.eval.uv.x.total_cmp(&b.eval.uv.x));
        for (i, row) in rows.into_iter().enumerate() {
            emit(&format!("{prefix}-{i}"), row);
        }
    }

    let (mut body, face) = folded(k);
    let use_ = bottom(k, &body, face, OrientType::Same);
    let edge = body.edgeuse(use_).unwrap().edge.unwrap();
    let parameter = body.edge(edge).unwrap().interval.min();
    emit("folded-step", evaluate_binormal_uv(k, &mut body, use_, parameter, false, &BinormalOptions::default()).unwrap());
    normalized_evaluations(k);
    binormal_step_offs(k);
    radial_sectors(k);
    loop_gaps(k);
    surface_gap_samples::capture(k);
    radial_sector_classes::capture(k);
    analytic_surface_comparison::capture(k);
}

fn rectangle(k: &mut Kernel, degree: usize) -> (Brep, FaceId) {
    rectangle_with_range(k, degree, [0., 1.], None)
}

fn rectangle_with_range(k: &mut Kernel, degree: usize, range: [f64; 2], middle_bottom: Option<f64>) -> (Brep, FaceId) {
    let corners = [[0., 0.], [4., 0.], [4., 3.], [0., 3.]];
    let mut spatial = Vec::new();
    let mut uv = Vec::new();
    for i in 0..4 {
        let d = if i == 0 { degree } else { 1 };
        let a = corners[i];
        let b = corners[(i + 1) % 4];
        let mut points = vec![CPoint::new(a[0], a[1], 0., NOW); d];
        points.push(CPoint::new(b[0], b[1], 0., NOW));
        let mut knots = [vec![range[0]; d + 1], vec![range[1]; d + 1]].concat();
        if let Some(x) = middle_bottom.filter(|_| i == 0) {
            points.insert(1, CPoint::new(x, 0., 0., NOW));
            knots.insert(2, (range[0] + range[1]) / 2.);
        }
        let net = crv_basic::Curve::new(points, d, knots).unwrap();
        spatial.push(Some(Curve::from(BSplineCurve::from_nurb(net.clone(), 3, false))));
        uv.push(Curve::from(BSplineCurve::from_nurb(net, 2, false)));
    }
    let domain = Extent2d::from_bounds(0., 0., 4., 3.);
    let surface = Surface::from(Plane::new(Point3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &domain));
    make_face(k, surface, &domain, spatial, uv)
}

fn normalized_evaluations(k: &mut Kernel) {
    use solidcore::topology::{edgeuse::p3::{normalized_evaluate, normalized_evaluate_read_only, NormalizedEval}, face::p2::uv_domain};

    let (mut body, face) = rectangle_with_range(k, 1, [2., 8.], None);
    let forward = bottom(k, &body, face, OrientType::Same);
    let backward = bottom(k, &body, face, OrientType::Opposite);
    for (name, use_, fraction, uv, tangent) in [("spatial-forward", forward, 0.25, false, true),
        ("spatial-backward", backward, 0.75, false, true), ("uv-backward", backward, 0.75, true, true),
        ("uv-point", forward, 0.25, true, false)] {
        emit_sample(name, normalized_evaluate_read_only(k, &body, use_, fraction, uv, tangent).unwrap());
    }
    eu::delete_uv_trim_curve(&mut body, forward).unwrap();
    assert!(eu::uv_trim_curve(&body, forward).unwrap().0.is_none());
    emit_sample("uv-project", normalized_evaluate_read_only(k, &body, backward, 0.75, true, true).unwrap());
    assert!(eu::uv_trim_curve(&body, forward).unwrap().0.is_none());
    emit_sample("uv-recover", normalized_evaluate(k, &mut body, backward, 0.75, true, true, true).unwrap());
    assert!(eu::uv_trim_curve(&body, forward).unwrap().0.is_some());

    let (corner_body, corner_face) = rectangle_with_range(k, 1, [2., 8.], Some(1.));
    let corner = bottom(k, &corner_body, corner_face, OrientType::Same);
    emit_sample("spatial-knot", normalized_evaluate_read_only(k, &corner_body, corner, 0.5, false, true).unwrap());
    let (stationary_body, stationary_face) = rectangle_with_range(k, 2, [2., 8.], None);
    let stationary = bottom(k, &stationary_body, stationary_face, OrientType::Same);
    emit_sample("spatial-stationary", normalized_evaluate_read_only(k, &stationary_body, stationary, 0., false, true).unwrap());

    let mut sphere = create_sphere(k, Point3::ZERO, 2.).unwrap();
    let face = sphere.face_list()[0];
    let domain = uv_domain(&sphere, face).unwrap();
    let (u, v) = (domain.u_interval(), domain.v_interval());
    let mut occurrences: Vec<_> = uses(&sphere, face, OrientType::Same).into_iter().map(|use_| {
        let sample = normalized_evaluate_read_only(k, &sphere, use_, 0.25, true, true).unwrap();
        (use_, sample)
    }).collect();
    occurrences.sort_by(|a, b| a.1.point.x.total_cmp(&b.1.point.x));
    for (index, (use_, sample)) in occurrences.iter().enumerate() {
        let length = eu::uv_trim_curve(&sphere, *use_).unwrap().0.unwrap().natural_interval().length();
        let tangent = sample.first_deriv.unwrap();
        super::super::row(&format!("normalized-edge-use-sphere-{index}"), [(sample.point.x - u.min()) / u.length(),
            (sample.point.y - v.min()) / v.length(), tangent.x * length / u.length(), tangent.y * length / v.length()]);
    }
    let pole_use = occurrences[0].0;
    let vertex = normalized_evaluate_read_only(k, &sphere, pole_use, 0., false, true).unwrap();
    eu::delete_uv_trim_curve(&mut sphere, pole_use).unwrap();
    let sample = normalized_evaluate_read_only(k, &sphere, pole_use, 0., true, true).unwrap();
    let tangent = sample.first_deriv.unwrap();
    super::super::row("normalized-edge-use-pole-projection", [vertex.point.z, tangent.x, tangent.y]);

    fn emit_sample(name: &str, sample: NormalizedEval) {
        super::super::row(&format!("normalized-edge-use-{name}"), [sample.point.x, sample.point.y, sample.point.z]
            .into_iter().chain(sample.first_deriv.into_iter().flat_map(|d| [d.x, d.y, d.z])));
    }
}

fn folded(k: &mut Kernel) -> (Brep, FaceId) {
    let controls = [Vec3::ZERO, Vec3::X, Vec3::new(1., 0., 1.)].into_iter()
        .map(|p| vec![CPoint::weighted(p, NOW), CPoint::weighted(p + Vec3::Y, NOW)]).collect();
    let net = srf_basic::Surface::new(controls, 1, 1, vec![0., 0., 0.5, 1., 1.], vec![0., 0., 1., 1.]).unwrap();
    let support = Surface::from(BSplineSurface::from_nurb(net, false));
    let directions = [0.49, 0.5, 0.51].into_iter().flat_map(|u| {
        let direction = support.compute_param_direction(k, Vec2::new(u, 0.35), Vec3::X).unwrap();
        [direction.x, direction.y]
    });
    super::super::row("surface-parameter-direction-fold", directions);
    let bounds = Extent2d::from_bounds(0., 0., 1., 1.);
    let corners = [[0.5, 0.], [1., 0.], [1., 1.], [0.5, 1.]];
    let mut spatial = Vec::new();
    let mut uv = Vec::new();
    for i in 0..4 {
        let [a, b] = [corners[i], corners[(i + 1) % 4]];
        spatial.push(Some(line([1., a[1], 2. * a[0] - 1.], [1., b[1], 2. * b[0] - 1.], 3)));
        uv.push(line([a[0], a[1], 0.], [b[0], b[1], 0.], 2));
    }
    fn line(a: [f64; 3], b: [f64; 3], dimension: u64) -> Curve {
        let controls = [a, b].into_iter().map(|[x, y, z]| CPoint::new(x, y, z, NOW)).collect();
        let net = crv_basic::Curve::new(controls, 1, vec![0., 0., 1., 1.]).unwrap();
        Curve::from(BSplineCurve::from_nurb(net, dimension, false))
    }
    make_face(k, support, &bounds, spatial, uv)
}

fn make_face(k: &mut Kernel, surface: Surface, domain: &Extent2d, spatial: Vec<Option<Curve>>, uv: Vec<Curve>) -> (Brep, FaceId) {
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let region = body.infinite_region();
    let mut state = ArenaNotifyState::new(&body);
    let input = FaceCurvesInput { loops: vec![4], curves_3d: Some(spatial), uv_curves: Some(uv),
        orientations: vec![OrientType::Same; 4], loop_points: vec![] };
    let face = make_face_with_curves(k, &mut body, region, input, surface, domain, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
    (body, face)
}

fn uses(body: &Brep, face: FaceId, orientation: OrientType) -> Vec<EdgeuseId> {
    let (a, b) = faceuses(body, face).unwrap();
    let face_use = [a.unwrap(), b.unwrap()].into_iter().find(|&id| body.faceuse(id).unwrap().orientation == orientation).unwrap();
    eu::faceuse_loopuses(body, face_use, false, None).unwrap().into_iter()
        .flat_map(|id| eu::loopuse_edgeuses(body, id).unwrap()).collect()
}

fn bottom(k: &Kernel, body: &Brep, face: FaceId, orientation: OrientType) -> EdgeuseId {
    uses(body, face, orientation).into_iter().find(|&use_| {
        let edge = body.edge(body.edgeuse(use_).unwrap().edge.unwrap()).unwrap();
        let curve = edge.curve.as_ref().unwrap();
        [edge.interval.min(), edge.interval.max()].into_iter().all(|p| curve.evaluate_point(k, p).unwrap().y == 0.)
    }).unwrap()
}

fn emit(name: &str, value: BinormalUv) {
    let e = value.eval;
    let d = value.uv_vector.unwrap_or(Vec2::new(0., 0.));
    super::super::row(&format!("edge-use-binormal-{name}"), [e.point.x, e.point.y, e.point.z, e.tangent.x, e.tangent.y, e.tangent.z,
        e.face_normal.x, e.face_normal.y, e.face_normal.z, e.binormal.x, e.binormal.y, e.binormal.z, e.uv.x, e.uv.y, d.x, d.y]);
}

fn parameter_directions(k: &Kernel) {
    for (name, u, v, vector) in [
        ("skew", Vec3::new(3., 0., 0.), Vec3::new(1., 2., 0.), Vec3::new(3., 4., 5.)),
        ("zero", Vec3::new(3., 0., 0.), Vec3::new(1., 2., 0.), Vec3::ZERO),
        ("dependent", Vec3::X, Vec3::new(2., 0., 0.), Vec3::Y),
    ] {
        let controls = [Vec3::ZERO, u].into_iter().map(|p| vec![CPoint::weighted(p, NOW), CPoint::weighted(p + v, NOW)]).collect();
        let net = srf_basic::Surface::new(controls, 1, 1, vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]).unwrap();
        let surface = Surface::from(BSplineSurface::from_nurb(net, false));
        let result = surface.compute_param_direction(k, Vec2::new(0.35, 0.65), vector);
        let row = result.map_or([0., 0., 0.], |d| [1., d.x, d.y]);
        super::super::row(&format!("surface-parameter-direction-{name}"), row);
    }
}

fn binormal_step_offs(k: &mut Kernel) {
    use solidcore::topology::edgeuse::p2::{BinormalEval, StepOffOptions, evaluate_binormal_step_off_into};
    let (mut rectangle, face) = rectangle(k, 1);
    let use_ = bottom(k, &rectangle, face, OrientType::Same);
    let edge = rectangle.edgeuse(use_).unwrap().edge.unwrap();
    let parameter = rectangle.edge(edge).unwrap().interval.evaluate(0.25);
    for (name, distance, center_point, plane_normal) in [
        ("zero", 0., None, None),
        ("planar", 0.4, None, None),
        ("custom-plane", 0.3, Some(Point3::new(1.05, 0.15, 0.)), Some(Vec3::new(1., 1., 0.))),
        ("outside", 4., None, None),
        ("fallback", 0.4, Some(Point3::new(1., 0., 2.)), None),
    ] {
        let options = StepOffOptions { center_point, plane_normal, ..Default::default() };
        let mut out = evaluate_binormal_uv(k, &mut rectangle, use_, parameter, false, &Default::default()).unwrap().eval;
        let result = evaluate_binormal_step_off_into(k, &mut rectangle, use_, parameter, distance, &options, &mut out);
        emit_step(name, result.is_ok(), out);
    }

    let mut sphere = create_sphere(k, Point3::ZERO, 2.).unwrap();
    let face = sphere.face_list()[0];
    let mut used: Vec<_> = uses(&sphere, face, OrientType::Same).into_iter().map(|use_| {
        let e = sphere.edgeuse(use_).unwrap().edge.unwrap();
        (use_, sphere.edge(e).unwrap().interval.mid())
    }).collect();
    let mut samples = Vec::new();
    for (use_, parameter) in used.drain(..) {
        let mut out = evaluate_binormal_uv(k, &mut sphere, use_, parameter, false, &Default::default()).unwrap().eval;
        let u = out.uv.x;
        let found = evaluate_binormal_step_off_into(k, &mut sphere, use_, parameter, 0.2, &Default::default(), &mut out).is_ok();
        samples.push((u, found, out));
    }
    samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (index, (_, found, frame)) in samples.into_iter().enumerate() {
        emit_step(&format!("sphere-{index}"), found, frame);
    }

    fn emit_step(name: &str, found: bool, e: BinormalEval) {
        super::super::row(&format!("edge-binormal-step-{name}"), [u8::from(found) as f64, e.point.x, e.point.y,
            e.point.z, e.tangent.x, e.tangent.y, e.tangent.z, e.face_normal.x, e.face_normal.y, e.face_normal.z,
            e.binormal.x, e.binormal.y, e.binormal.z, e.uv.x, e.uv.y]);
    }
}

fn radial_sectors(k: &mut Kernel) {
    use solidcore::{EdgeId, primitive::{api_curves::create_line_segment, api_primitives::{create_box, create_cylinder}},
        query::api_queries::{edge_closest_point, get_edges}, sweep::api_brep::create_linear_sweep,
        topology::{edge, edgeuse::{p2::{is_convex_radial_sector, is_tangent_sector}, p3::calc_sector_angle}}};

    let mut box_body = create_box(k, Point3::ZERO, 10., 6., 4.).unwrap();
    let edge = pick(k, &box_body, Point3::new(5., 0., 4.));
    let use_ = material_use(&box_body, edge);
    emit_sector(k, &mut box_body, use_, "box", 0.5, false);
    edge::set_tolerance(&mut box_body, edge, 0.01, true, true).unwrap();
    emit_sector(k, &mut box_body, use_, "box-step", 0.5, true);
    // Current SolidCore always propagates the step-off failure.
    let previous_fixes = k.fixes;
    if let Some(flag) = k.fixes.flag_mut("edgeuse_convexity_propagates_step_off_failure") {
        *flag = true;
    }
    edge::set_tolerance(&mut box_body, edge, 1., true, true).unwrap();
    emit_sector(k, &mut box_body, use_, "box-failed-step", 0.5, true);
    k.fixes = previous_fixes;

    let mut l = prism(k, &[[0., 0.], [10., 0.], [10., 4.], [4., 4.], [4., 10.], [0., 10.]]);
    for (key, point) in [("l-inner", Point3::new(4., 4., 2.5)), ("l-outer", Point3::new(10., 0., 2.5))] {
        let use_ = material_use(&l, pick(k, &l, point));
        emit_sector(k, &mut l, use_, key, 0.5, false);
    }
    let a = 0.3f64.to_radians();
    let mut kink = prism(k, &[[0., 0.], [10., 0.], [20., 10. * a.tan()], [20., 12.], [0., 12.]]);
    let use_ = material_use(&kink, pick(k, &kink, Point3::new(10., 0., 2.5)));
    emit_sector(k, &mut kink, use_, "kink-narrow", 0.2, false);
    emit_sector(k, &mut kink, use_, "kink-wide", 0.5, false);

    let mut cylinder = create_cylinder(k, Point3::ZERO, 3., 7.).unwrap();
    let use_ = material_use(&cylinder, pick(k, &cylinder, Point3::new(3., 0., 3.5)));
    emit_sector(k, &mut cylinder, use_, "cylinder-seam", 0.5, false);
    let (mut lamina, face) = rectangle(k, 1);
    let use_ = bottom(k, &lamina, face, OrientType::Same);
    emit_sector(k, &mut lamina, use_, "lamina", 0., false);

    fn emit_sector(k: &Kernel, body: &mut Brep, use_: EdgeuseId, key: &str, tol: f64, step: bool) {
        let tangent = is_tangent_sector(k, body, use_, tol, false, true);
        let coincident = is_tangent_sector(k, body, use_, tol, true, true);
        let convex = is_convex_radial_sector(k, body, use_, 3, step, tol);
        super::super::row(&format!("edge-radial-sector-{key}"), [tangent, coincident, convex].map(|answer| {
            answer.map_or(-1., |v| u8::from(v) as f64)
        }));
        let interval = body.edge(body.edgeuse(use_).unwrap().edge.unwrap()).unwrap().interval;
        let mate = eu::mate(body, use_).unwrap().unwrap();
        let angles = [use_, mate].map(|item| calc_sector_angle(k, body, item, interval.evaluate(0.37)).unwrap());
        super::super::row(&format!("edge-sector-angle-{key}"), angles);
    }

    fn pick(k: &Kernel, body: &Brep, point: Point3) -> EdgeId {
        get_edges(body).unwrap().into_iter().filter_map(|edge| edge_closest_point(k, body, edge, point).ok()
            .map(|contact| (contact.closest.distance, edge)))
            .min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1
    }

    fn material_use(body: &Brep, edge: EdgeId) -> EdgeuseId {
        edge::edgeuses(body, edge, None, None).unwrap().into_iter().find(|&use_| {
            let face = eu::faceuse(body, use_).unwrap().unwrap();
            let region = eu::faceuse_region(body, face).unwrap().unwrap();
            body.region(region).unwrap().is_void() == 0
        }).unwrap()
    }

    fn prism(k: &mut Kernel, points: &[[f64; 2]]) -> Brep {
        let curves: Vec<_> = (0..points.len()).map(|i| {
            let (a, b) = (points[i], points[(i + 1) % points.len()]);
            Curve::from(create_line_segment(Point3::new(a[0], a[1], 0.), Point3::new(b[0], b[1], 0.)).unwrap())
        }).collect();
        create_linear_sweep(k, &curves.iter().map(Some).collect::<Vec<_>>(), Vec3::Z, 5., true).unwrap()
    }
}

fn loop_gaps(k: &mut Kernel) {
    for name in ["closed", "authored", "projected", "spline-projected"] {
        let projected = name.ends_with("projected");
        let (mut body, face) = rectangle_with_range(k, 1, [2., 8.], None);
        let front = bottom(k, &body, face, OrientType::Same);
        let back = bottom(k, &body, face, OrientType::Opposite);
        for occurrence in uses(&body, face, OrientType::Same) {
            let edge = body.edge(body.edgeuse(occurrence).unwrap().edge.unwrap()).unwrap();
            let points = [edge.interval.min(), edge.interval.max()].map(|t| {
                let p = edge.curve.as_ref().unwrap().evaluate_point(k, t).unwrap();
                [p.x, p.y, 0.]
            });
            eu::set_member_uv_trim_curve(&mut body, occurrence, line(points, 2), None).unwrap();
        }
        if name != "closed" {
            let edge = body.edgeuse(front).unwrap().edge.unwrap();
            let heights = if name == "spline-projected" { [0.002, 0.057] } else { [0.12, 0.05] };
            body.edge_mut(edge).unwrap().curve = Some(line([[0.2, 0.1, heights[0]], [3.8, 0.15, heights[1]]], 3));
            eu::set_member_uv_trim_curve(&mut body, front, line([[0.35, 0.35, 0.], [3.65, 0.55, 0.]], 2), None).unwrap();
            if projected {
                eu::delete_uv_trim_curve(&mut body, front).unwrap();
                assert!(eu::uv_trim_curve(&body, front).unwrap().0.is_none());
            }
        }
        if name == "spline-projected" {
            let net = srf_basic::Surface::new(
                vec![vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0., 3., 0., NOW)],
                    vec![CPoint::new(4., 0., 0., NOW), CPoint::new(4., 3., 1.2, NOW)]],
                1, 1, vec![0., 0., 4., 4.], vec![0., 0., 3., 3.],
            ).unwrap();
            body.face_mut(face).unwrap().surface = Some(Surface::from(BSplineSurface::from_nurb(net, false)));
        }
        for (sense, use_) in [("front", front), ("back", back)] {
            let prior = eu::cw_edgeuse(&body, use_).unwrap().unwrap();
            assert!(eu::uv_trim_curve(&body, prior).unwrap().0.is_some());
            assert_eq!(eu::uv_trim_curve(&body, use_).unwrap().0.is_some(), !projected);
            let gap = eu::calc_edge_ccw_edge_gap(k, &mut body, use_, true, false).unwrap().unwrap();
            let (end, start) = solidcore::heal::gap::Gap::from(gap).gap_end_points(k, &mut body).unwrap();
            let uv = eu::start_point_uv_loop_gap(k, &body, use_).unwrap();
            super::super::row(&format!("edge-loop-gap-{name}-{sense}"), [
                gap.gap_3d, gap.edge_t0, gap.edge_t1, end.x, end.y, end.z, start.x, start.y, start.z, uv,
            ]);
        }
    }

    fn line(points: [[f64; 3]; 2], dimension: u64) -> Curve {
        let controls = points.into_iter().map(|[x, y, z]| CPoint::new(x, y, z, NOW)).collect();
        let net = crv_basic::Curve::new(controls, 1, vec![2., 2., 8., 8.]).unwrap();
        Curve::from(BSplineCurve::from_nurb(net, dimension, false))
    }
}
