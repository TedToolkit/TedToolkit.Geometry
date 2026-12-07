use solidcore::{
    Kernel, Point3, Vec3,
    curve::curve::Curve,
    geom::{extent2d::Extent2d, tol::USE_DEFAULT, vector2d::Vec2},
    math::Point2,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface_n_lib::p2::OrientType,
        crv_basic, math::CPoint},
    query::{r#loop::contains_uv_point, poly::PolyBrep, poly_properties::{
        MassPropertiesType, poly_brep_compute_mass_properties, poly_brep_compute_volume, poly_brep_is_manifold_solid,
    }},
    surface::{plane::Plane, surface::Surface},
    topology::{brep::{p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}},
        brep_cache::{CacheObject, arena_identity}, edge, edgeuse::p1::delete_uv_trim_curve},
};

pub(super) fn run() {
    let mut k = Kernel::default();
    loop_queries(&mut k);
    poly_properties(&k);
}

fn loop_queries(k: &mut Kernel) {
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let region = body.infinite_region();
    let mut state = ArenaNotifyState::new(&body);
    let domain = Extent2d::from_bounds(-2., -2., 7., 5.);
    let surface = Surface::from(Plane::new(Point3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &domain));
    let outer = [[0., 0.], [4., 0.], [4., 3.], [0., 3.]];
    let inner = [[1., 1.], [1., 2.], [3., 2.], [3., 1.]];
    let mut spatial = Vec::new();
    let mut uv = Vec::new();
    for (loop_index, corners) in [outer, inner].iter().enumerate() {
        for i in 0..4 {
            let [a, b] = [corners[i], corners[(i + 1) % 4]];
            let bowed = loop_index == 0 && i == 1;
            let points = if bowed { vec![(a, 1.), ([6., 1.5], 0.8), (b, 1.)] } else { vec![(a, 1.), (b, 1.)] };
            let degree = points.len() - 1;
            let controls = points.into_iter().map(|([x, y], w)| CPoint::weighted(Vec3::new(x, y, 0.), w)).collect();
            let knots = [vec![2.; degree + 1], vec![8.; degree + 1]].concat();
            let net = crv_basic::Curve::new(controls, degree, knots).unwrap();
            spatial.push(Some(Curve::from(BSplineCurve::from_nurb(net.clone(), 3, false))));
            uv.push(Curve::from(BSplineCurve::from_nurb(net, 2, false)));
        }
    }
    let input = FaceCurvesInput { loops: vec![4, 4], curves_3d: Some(spatial), uv_curves: Some(uv),
        orientations: vec![OrientType::Same; 8], loop_points: vec![Point3::new(0.5, 0.5, 0.)] };
    let face = make_face_with_curves(k, &mut body, region, input, surface, &domain, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
    let loops = body.face(face).unwrap().loops.clone();
    let cases = [
        ("outer-inside", 0, [2., 1.5]), ("outer-outside", 0, [2., -0.1]), ("outer-edge", 0, [2.5, 0.]),
        ("curved-inside", 0, [4.5, 1.5]), ("curved-edge", 0, [4. + 8. / 9., 1.5]),
        ("inner-inside", 1, [2., 1.5]), ("inner-outside", 1, [0.5, 1.5]), ("inner-edge", 1, [1., 1.75]),
        ("point", 2, [0.5, 0.5]),
    ];
    let mut bottom = None;
    for (name, loop_index, uv) in cases {
        let result = contains_uv_point(k, &mut body, loops[loop_index], None, Point2::new(uv[0], uv[1]), 0.).unwrap();
        if name == "outer-edge" {
            bottom = result.on_edge;
        }
        super::row(&format!("loop-containment-{name}"), [result.containment.code() as f64, result.orientation as u8 as f64,
            f64::from(result.on_edge.is_some()), result.edge_param]);
    }
    for usage in edge::edgeuses(&body, bottom.unwrap(), None, None).unwrap() {
        delete_uv_trim_curve(&mut body, usage).unwrap();
    }
    let recovered = contains_uv_point(k, &mut body, loops[0], None, Point2::new(0.5, 0.5), 0.).unwrap();
    super::row("loop-containment-recovered", [recovered.containment.code() as f64, recovered.orientation as u8 as f64, 0., 0.]);
}

fn poly_properties(k: &Kernel) {
    let cube = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.], [0., 0., 1.],
        [1., 0., 1.], [1., 1., 1.], [0., 1., 1.]];
    let cube_faces: &[&[usize]] = &[&[0, 3, 2, 1], &[4, 5, 6, 7], &[0, 1, 5, 4], &[1, 2, 6, 5], &[2, 3, 7, 6], &[3, 0, 4, 7]];
    let cube_extra = [cube_faces, &cube_faces[..1]].concat();
    let tetra = [[9., -7., 5.], [11., -7., 5.], [9., -4., 5.], [9., -7., 9.]];
    let tetra_faces: &[&[usize]] = &[&[0, 2, 1], &[0, 1, 3], &[0, 3, 2], &[1, 2, 3]];
    let triangle = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
    let triangle_faces: &[&[usize]] = &[&[0, 1, 2]];
    for (name, points, faces, reversed, origin) in [
        ("cube", &cube[..], cube_faces, false, Point3::ZERO),
        ("cube-reversed", &cube[..], cube_faces, true, Point3::ZERO),
        ("cube-extra", &cube[..], &cube_extra, false, Point3::ZERO),
        ("tetra", &tetra[..], tetra_faces, false, Point3::new(1., -2., 3.)),
        ("tetra-reversed", &tetra[..], tetra_faces, true, Point3::new(1., -2., 3.)),
        ("triangle", &triangle[..], triangle_faces, false, Point3::ZERO),
        ("tetra-open", &tetra[..], &tetra_faces[..3], false, Point3::new(1., -2., 3.)),
    ] {
        let mut poly = PolyBrep::new(k, 1e-5);
        let region = poly.add_region().unwrap();
        let shell = poly.add_shell(region).unwrap();
        let vertices: Vec<_> = points.iter().map(|p| poly.add_vertex(k, Vec3::from_array(*p), 1e-5).unwrap()).collect();
        let mut edges = std::collections::BTreeMap::<_, Vec<_>>::new();
        for &indices in faces {
            let face = poly.add_face(k, shell, 1e-5, None).unwrap();
            let lp = poly.start_poly_edge_loop(face).unwrap();
            let mut order = indices.to_vec();
            if reversed {
                order.reverse();
            }
            for j in 0..order.len() {
                let a = order[j];
                let b = order[(j + 1) % order.len()];
                let edge = poly.add_poly_edge(k, lp, 1e-5, Vec3::from_array(points[a]), Vec3::from_array(points[b]), vertices[a]).unwrap();
                edges.entry((a.min(b), a.max(b))).or_default().push(edge);
            }
            poly.finish_poly_edge_loop(lp).unwrap();
        }
        for uses in edges.values().filter(|uses| uses.len() > 1) {
            poly.link_radials(uses).unwrap();
        }
        let manifold = poly_brep_is_manifold_solid(&poly).unwrap();
        let signed = poly_brep_compute_volume(k, &mut poly).unwrap();
        let area = poly.compute_properties(k, origin, MassPropertiesType::Area).unwrap().area;
        let mass = poly_brep_compute_mass_properties(k, &mut poly, 2., origin).ok();
        super::row(&format!("poly-properties-{name}"), [f64::from(manifold), signed, area, f64::from(mass.is_some())]
            .into_iter().chain(mass.into_iter().flat_map(|m| [m.area, m.volume, m.mass, m.centroid.x, m.centroid.y,
                m.centroid.z, m.moments_of_inertia.x, m.moments_of_inertia.y, m.moments_of_inertia.z,
                m.products_of_inertia.x, m.products_of_inertia.y, m.products_of_inertia.z])));
    }
}
