use solidcore::{
    Brep, EdgeId, FaceId, Kernel, Point3, VertexId,
    curve::{crv_on_surf::CrvOnSurf, curve::Curve},
    geom::tol::USE_DEFAULT,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface_n_lib::p2::OrientType, crv_basic, math::{CPoint, NOW}},
    primitive::api_curves::create_line_segment,
    topology::{
        brep::{p3::{new_brep, with_kernel_callbacks}, p5::{EdgeInFace, make_edge_in_face_with_uv_curve},
            p9::make_vertex_loop, sheet::face_on},
        face::{p2::loops, p3::compute_loop_orientation, p4::edges},
    },
};

pub(super) fn capture(k: &mut Kernel) {
    let points = [[0.42, 0.45], [0.30, 0.45], [0.30, 0.55], [0.42, 0.55]];
    for (reverse, name) in [(false, "forward"), (true, "reverse")] {
        let (mut body, face, support, bounds) = super::fixture::holed_bowl(k).unwrap();
        body.set_editing_enabled(true);
        if !reverse {
            super::super::row("face-uv-winding-holed-bowl", directions(k, &mut body, face));
        }
        let mut order = points;
        if reverse {
            order.reverse();
        }
        let uv = polyline_curve(order, 2);
        let curve = Curve::from(CrvOnSurf::new(k, uv.clone(), support, Some(bounds), 3).unwrap());
        let interval = curve.natural_interval();
        let a = super::split_at_xy(k, &mut body, curve.evaluate_point(k, interval.min()).unwrap());
        let b = super::split_at_xy(k, &mut body, curve.evaluate_point(k, interval.max()).unwrap());
        let cut = insert(k, &mut body, face, a, b, curve, Some(uv));
        record(k, &mut body, face, cut, &format!("hole-{name}"));
    }

    let plane = solidcore_record::brep::Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] };
    let eval = solidcore_convert::surface(&plane).unwrap();
    let (support, bounds) = solidcore::surface::from_parameters::from_parameters(k, &eval, [[0., 2.], [-1., 1.]]).unwrap();
    let mut sheet = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    face_on(k, &mut sheet, support, &bounds).unwrap();
    sheet.set_editing_enabled(true);
    let face = sheet.face_list()[0];
    let a = Point3::new(0.5, 0., 0.);
    let b = Point3::new(1.5, 0., 0.);
    let (start, end) = with_kernel_callbacks(k, &mut sheet, |_, body, env| {
        let start = make_vertex_loop(body, face, a, OrientType::Opposite, env)?.1;
        let end = make_vertex_loop(body, face, b, OrientType::Opposite, env)?.1;
        Ok((start, end))
    }).unwrap();
    super::super::row("face-uv-winding-with-vertex-loops", directions(k, &mut sheet, face));
    let straight = Curve::from(create_line_segment(a, b).unwrap());
    let strut = insert(k, &mut sheet, face, start, end, straight, None);
    assert!(strut.face.is_none());
    let path = [[0.5, 0.], [0.5, 0.5], [1.5, 0.5], [1.5, 0.]];
    let cut = insert(k, &mut sheet, face, start, end, polyline_curve(path, 3), Some(polyline_curve(path, 2)));
    record(k, &mut sheet, face, cut, "interior-strut");
}

fn polyline_curve(points: [[f64; 2]; 4], dimension: u64) -> Curve {
    let controls = points.into_iter().map(|[x, y]| CPoint::new(x, y, 0., NOW)).collect();
    let curve = crv_basic::Curve::new(controls, 1, vec![0., 0., 1. / 3., 2. / 3., 1., 1.]).unwrap();
    Curve::from(BSplineCurve::from_nurb(curve, dimension, false))
}

fn insert(k: &mut Kernel, body: &mut Brep, face: FaceId, start: VertexId, end: VertexId, curve: Curve, uv: Option<Curve>) -> EdgeInFace {
    let mut result = EdgeInFace::default();
    let interval = curve.natural_interval();
    make_edge_in_face_with_uv_curve(k, body, true, Some(face), Some(start), Some(end), curve, uv, interval,
        OrientType::Same, 1e-5, &mut result, None).unwrap();
    result
}

fn directions(k: &Kernel, body: &mut Brep, face: FaceId) -> Vec<f64> {
    loops(body, face, false, None).unwrap().into_iter().map(|loop_| {
        match compute_loop_orientation(k, body, face, loop_, None, false).unwrap() {
            OrientType::Same => 1.,
            OrientType::Opposite => -1.,
            _ => 0.,
        }
    }).collect()
}

fn record(k: &Kernel, body: &mut Brep, face: FaceId, cut: EdgeInFace, name: &str) {
    fn incidence(body: &Brep, id: EdgeId) -> f64 { body.edge(id).unwrap().edgeuses.len() as f64 / 2. }

    let added = cut.face.unwrap();
    let mut row = vec![body.face_list().len() as f64, body.vertex_list().len() as f64, body.edge_list().len() as f64,
        incidence(body, cut.edge.unwrap())];
    for id in [face, added] {
        let winds = directions(k, body, id);
        row.extend([winds.len() as f64, edges(body, id, None, false, None).unwrap().len() as f64]);
        row.extend(winds);
    }
    super::super::row(&format!("inner-loop-section-{name}"), row);
}
