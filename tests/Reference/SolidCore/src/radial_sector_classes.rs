use solidcore::{
    Brep, EdgeId, FaceId, Kernel, Point3, Vec3,
    curve::curve::Curve,
    geom::{extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
        crv_basic, math::{CPoint, NOW}, srf_basic},
    primitive::{api_curves::create_line_segment, api_primitives::create_box},
    query::{api_queries::{edge_closest_point, get_edges}, edge::{radial_sector_classify, radial_sector_classify_between, radial_sector_of_curve_classify}},
    surface::{plane::Plane, surface::Surface},
    topology::{EdgeuseId, edge, edgeuse::p3::{BinormalOptions, evaluate_binormal_uv}},
};

#[path = "plane_gap_cases.rs"]
mod plane_gap_cases;
#[path = "joined_sheet_fixture.rs"]
mod joined_sheet_fixture;

pub(super) fn capture(k: &mut Kernel) {
    let mut body = create_box(k, Point3::ZERO, 10., 6., 4.).unwrap();
    let point = Point3::new(5., 0., 4.);
    let edge = pick(k, &body, point);
    let sector = sector_use(k, &mut body, edge);
    let radial = super::eu::radial(&body, sector).unwrap().unwrap();
    for (name, reference) in [("first", sector), ("second", radial)] {
        let mate = super::eu::mate(&body, reference).unwrap().unwrap();
        let values = [reference, mate].map(|use_| radial_sector_classify(k, &mut body, edge, 0.5, sector, use_).unwrap().code() as f64);
        super::super::super::row(&format!("radial-class-shared-{name}"), values);
    }

    let reverse_sector = super::eu::mate(&body, sector).unwrap().unwrap();
    for (name, inward) in [("inside", Vec3::new(0., 1., -1.)), ("outside", Vec3::new(0., -1., 1.)),
        ("first", Vec3::Y), ("second", -Vec3::Z), ("near-inside", Vec3::new(0., 1., -1e-5)),
        ("near-outside", Vec3::new(0., 1., 1e-5)), ("near-coincident", Vec3::new(0., 1., 1e-6))]
    {
        let (mut candidate, face) = sheet(k, Point3::new(0., 0., 4.), inward);
        let candidate_use = super::bottom(k, &candidate, face, OrientType::Same);
        let candidate_mate = super::eu::mate(&candidate, candidate_use).unwrap().unwrap();
        let values = [(sector, candidate_use), (sector, candidate_mate), (reverse_sector, candidate_use)].map(|(base, other)| {
            radial_sector_classify_between(k, &mut body, edge, 0.5, base, Some(&mut candidate), other).unwrap().code() as f64
        });
        super::super::super::row(&format!("radial-class-other-{name}"), values);
    }

    let parameter = body.edge(edge).unwrap().interval.mid();
    for (name, direction) in [("inside", Vec3::new(0., 1., -1.)), ("outside", Vec3::new(0., -1., 1.)),
        ("first", Vec3::Y), ("second", -Vec3::Z), ("parallel", Vec3::X)]
    {
        let outgoing = point + direction;
        let forward = Curve::from(create_line_segment(point, outgoing).unwrap());
        let back = Curve::from(create_line_segment(outgoing, point).unwrap());
        let interval = Extent1d::from_min_max(0., 1.);
        let values = [(&forward, OrientType::Same, false), (&back, OrientType::Opposite, false), (&forward, OrientType::Same, true)]
            .map(|(curve, sense, force)| radial_sector_of_curve_classify(k, &mut body, edge, sector, parameter, curve, &interval, sense, force)
                .map_or(-1., |value| value.code() as f64));
        super::super::super::row(&format!("radial-class-curve-{name}"), values);
    }
    for (name, bend) in [("bend-inside", -0.5), ("bend-outside", 0.5)] {
        let mut controls = [point, point + 0.5 * Vec3::Y, point + Vec3::new(0., 1., bend)]
            .map(|p| CPoint::weighted(p, NOW)).to_vec();
        let mut values = Vec::new();
        for orient in [OrientType::Same, OrientType::Opposite] {
            let net = crv_basic::Curve::new(controls.clone(), 2, vec![0., 0., 0., 1., 1., 1.]).unwrap();
            let curve = Curve::from(BSplineCurve::from_nurb(net, 3, false));
            let interval = curve.natural_interval();
            let found = radial_sector_of_curve_classify(k, &mut body, edge, sector, parameter, &curve, &interval, orient, false).unwrap();
            values.push(found.code() as f64);
            controls.reverse();
        }
        super::super::super::row(&format!("radial-class-curve-{name}"), values);
    }

    edge::set_tolerance(&mut body, edge, 1e-4, true, true).unwrap();
    for (name, bend) in [("toward-material", -0.5), ("away-from-material", 0.5)] {
        let (mut candidate, face) = sheet(k, Point3::new(0., 0., 4.), Vec3::Y);
        let use_ = super::bottom(k, &candidate, face, OrientType::Same);
        let contact = candidate.edgeuse(use_).unwrap().edge.unwrap();
        edge::set_tolerance(&mut candidate, contact, 1e-4, true, true).unwrap();
        let controls = [0., 10.].into_iter().map(|x| {
            vec![CPoint::new(x, 0., 4., NOW), CPoint::new(x, 1.5, 4., NOW), CPoint::new(x, 3., 4. + 9. * bend, NOW)]
        }).collect();
        let net = srf_basic::Surface::new(controls, 1, 2, vec![0., 0., 10., 10.], vec![0., 0., 0., 3., 3., 3.]).unwrap();
        candidate.face_mut(face).unwrap().surface = Some(Surface::from(BSplineSurface::from_nurb(net, false)));
        let answer = radial_sector_classify_between(k, &mut body, edge, 0.5, sector, Some(&mut candidate), use_).unwrap();
        super::super::super::row(&format!("radial-class-tangent-{name}"), [answer.code() as f64]);
    }

    let (mut lamina, face) = sheet(k, Point3::new(0., 0., 4.), Vec3::Y);
    let use_ = super::bottom(k, &lamina, face, OrientType::Same);
    let edge = lamina.edgeuse(use_).unwrap().edge.unwrap();
    let (mut candidate, face) = sheet(k, Point3::new(0., 0., 4.), -Vec3::Z);
    let candidate_use = super::bottom(k, &candidate, face, OrientType::Same);
    let face_class = radial_sector_classify_between(k, &mut lamina, edge, 0.5, use_, Some(&mut candidate), candidate_use).unwrap();
    let curve = Curve::from(create_line_segment(point, point + Vec3::new(0., -1., 1.)).unwrap());
    let edge_parameter = lamina.edge(edge).unwrap().interval.mid();
    let curve_class = radial_sector_of_curve_classify(k, &mut lamina, edge, use_, edge_parameter, &curve,
        &curve.natural_interval(), OrientType::Same, false).unwrap();
    super::super::super::row("radial-class-lamina", [face_class.code() as f64, curve_class.code() as f64]);
    zero_sectors(k);
    plane_gap_cases::capture(k);
}

fn sheet(k: &mut Kernel, origin: Point3, ray: Vec3) -> (Brep, FaceId) {
    sheet_in_chart(k, origin, Vec3::X, ray, 10., 3.)
}

fn sheet_in_chart(k: &mut Kernel, origin: Point3, u: Vec3, ray: Vec3, width: f64, height: f64) -> (Brep, FaceId) {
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
    super::make_face(k, surface, &limits, spatial, uv)
}

fn zero_sectors(k: &mut Kernel) {
    let record = joined_sheet_fixture::joined_sheets(&[[1., 0.], [1., 0.]], &[0, 1]);
    let mut body = solidcore_convert::brep::to_kernel_body(k, &record, true).unwrap();
    let point = Point3::new(0., 0., 0.5);
    let contact = pick(k, &body, point);
    edge::set_tolerance(&mut body, contact, 1e-4, true, true).unwrap();
    let faces = body.face_list().to_vec();
    for &face in &faces {
        let controls = [0., 1.].into_iter().map(|z| {
            vec![CPoint::new(0., 0., z, NOW), CPoint::new(0.5, 0., z, NOW), CPoint::new(1., 0.5, z, NOW)]
        }).collect();
        let net = srf_basic::Surface::new(controls, 1, 2, vec![0., 0., 1., 1.], vec![0., 0., 0., 1., 1., 1.]).unwrap();
        body.face_mut(face).unwrap().surface = Some(Surface::from(BSplineSurface::from_nurb(net, false)));
    }
    let sector = edge::edgeuses(&body, contact, None, None).unwrap().into_iter().find(|&use_| {
        let side = super::eu::faceuse(&body, use_).unwrap().unwrap();
        body.faceuse(side).unwrap().orientation == OrientType::Same
    }).unwrap();
    let mate = super::eu::mate(&body, sector).unwrap().unwrap();
    for (name, inward) in [("first-side", Vec3::Y), ("mate-side", -Vec3::Y)] {
        let (mut candidate, _) = sheet_in_chart(k, Point3::ZERO, Vec3::Z, inward, 1., 0.00025);
        let candidate_edge = pick(k, &candidate, point);
        edge::set_tolerance(&mut candidate, candidate_edge, 1e-4, true, true).unwrap();
        let use_ = edge::edgeuses(&candidate, candidate_edge, None, None).unwrap().into_iter().find(|&use_| {
            let side = super::eu::faceuse(&candidate, use_).unwrap().unwrap();
            candidate.faceuse(side).unwrap().orientation == OrientType::Same
        }).unwrap();
        let values = [sector, mate].map(|bound| {
            radial_sector_classify_between(k, &mut body, contact, 0.5, bound, Some(&mut candidate), use_)
                .map_or(-1., |class| class.code() as f64)
        });
        super::super::super::row(&format!("radial-class-zero-{name}"), values);
    }
}

fn line(points: [Point3; 2], dim: u64) -> Curve {
    let controls = points.into_iter().map(|p| CPoint::weighted(p, NOW)).collect();
    let net = crv_basic::Curve::new(controls, 1, vec![2., 2., 8., 8.]).unwrap();
    Curve::from(BSplineCurve::from_nurb(net, dim, false))
}

fn pick(k: &Kernel, body: &Brep, point: Point3) -> EdgeId {
    get_edges(body).unwrap().into_iter().filter_map(|edge| edge_closest_point(k, body, edge, point).ok()
        .map(|contact| (contact.closest.distance, edge))).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1
}

fn sector_use(k: &Kernel, body: &mut Brep, edge: EdgeId) -> EdgeuseId {
    let parameter = body.edge(edge).unwrap().interval.mid();
    edge::edgeuses(body, edge, None, None).unwrap().into_iter().find(|&use_| {
        let face = super::eu::faceuse(body, use_).unwrap().unwrap();
        let region = super::eu::faceuse_region(body, face).unwrap().unwrap();
        body.region(region).unwrap().is_void() == 0 &&
            evaluate_binormal_uv(k, body, use_, parameter, false, &BinormalOptions::default()).unwrap().eval.face_normal.z < -0.9
    }).unwrap()
}
