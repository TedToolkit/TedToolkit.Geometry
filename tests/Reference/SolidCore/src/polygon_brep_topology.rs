use solidcore::{
    Brep, Kernel, Point3, Vec2, Vec3,
    geom::{
        a_object::CacheStore, attribute::{AttributeStore, ObjectKey}, axis2_placement::Axis2Placement,
        extent2d::Extent2d, geom_utility::p2::is_point_on_segment, object::ObjectRef,
    },
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic},
    query::{
        poly::{PolyBrep, PolyEdgeId, PolyFaceId, PolyNotifyEnv, PolyObjectKind},
        poly_properties::{poly_brep_compute_mass_properties, poly_brep_compute_volume, poly_brep_is_manifold_solid},
    },
    surface::{plane::Plane, sphere::Sphere, surface::Surface},
    topology::{Face, Shell, topology::NotifyRecords},
};

pub(super) fn run() {
    let k = Kernel::default();
    let vertices = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.], [0.5, 0.5, 1.],
        [8., 8., 2.], [9., 8., 2.], [8., 9., 2.], [10., 10., 3.]];
    let two_triangles: &[(usize, &[&[usize]])] = &[(0, &[&[0, 1, 2]]), (0, &[&[1, 3, 2]])];
    let three_radials: &[(usize, &[&[usize]])] = &[(0, &[&[0, 1, 2]]), (0, &[&[1, 3, 2]]),
        (1, &[&[1, 2, 4]]), (2, &[&[5, 6, 7]])];
    let mut paired = make_poly(&k, &vertices[..4], two_triangles, 1, &[0], &[]);
    record_copy("paired", &k, &mut paired);
    let mut nonmanifold = make_poly(&k, &vertices, three_radials, 3, &[0, 0, 2], &[&[1, 6, 5]]);
    record_copy("radial", &k, &mut nonmanifold);
    composite_queries(&k, &mut nonmanifold);
    holed_prism(&k);
    normals_and_transforms(&k);
    loop_queries(&k);
    edge_queries(&k);
    lifted_edge_queries(&k);
    tolerance_queries(&k);
    corner_geometry(&k);
}

fn tolerance_queries(k: &Kernel) {
    let vertices = [[0., 0., 0.], [2., 0., 0.], [2., 1., 0.02], [0., 1., 0.], [0., -1., 0.], [0., 0., 1.]];
    for (name, tolerance) in [("below", 0.1), ("within", 0.001), ("above", 1e-5), ("transform", 0.001)] {
        let mut body = make_poly(k, &vertices, &[(0, &[&[0, 1, 2, 3]]), (0, &[&[1, 0, 4]]), (0, &[&[0, 1, 5]])],
            1, &[0], &[&[0, 7, 4]]);
        let face = body.poly_faces(None).unwrap()[0];
        let edges = body.poly_edges(None).unwrap();
        let vertices = body.poly_vertices();
        body.face_set_tolerance(face, tolerance).unwrap();
        body.edge_set_tolerance(edges[2], 0.25).unwrap();
        body.vertex_set_tolerance(vertices[3], 0.25, false).unwrap();
        if name == "transform" {
            transform(k, &mut body, &Axis2Placement::default(), Vec3::new(2., 3., 4.));
        } else {
            body.face_normal(k, face, true, true).unwrap();
        }
        let mut row = vec![body.face_max_deviation(face).unwrap()];
        row.extend(vertices.iter().map(|&v| body.vertex_tolerance(v).unwrap()));
        row.extend(edges.iter().map(|&e| body.edge_tolerance(e).unwrap()));
        super::row(&format!("polygon-deviation-{name}"), row);
    }
}

fn corner_geometry(k: &Kernel) {
    let rotation = Axis2Placement::new(Vec3::new(2., -1., 4.), Vec3::Z, Vec3::Y);
    for (name, scale) in [("original", Vec3::new(1., 1., 1.)), ("reflect", Vec3::new(-2., 3., 4.)),
        ("flatten", Vec3::new(2., 3., 0.)), ("collapse", Vec3::new(0., 0., 2.)), ("rotate", Vec3::new(1., 1., 1.))] {
        let mut body = make_poly(k, &[[0., 0., 0.], [2., 0., 0.], [0., 1., 0.]], &[(0, &[&[0, 1, 2]])], 1, &[0], &[]);
        let edges = body.poly_edges(None).unwrap();
        let vertex = body.poly_vertices()[0];
        let normal = Vec3::new(1., 2., 3.);
        let shared = body.add_aux_data(normal, Vec2::new(0.25, 0.75)).unwrap();
        let single = body.add_aux_data(Vec3::Z, Vec2::new(1., 0.)).unwrap();
        let free = body.add_aux_data(Vec3::Y, Vec2::new(5., -3.)).unwrap();
        body.aux_data_mut(shared).unwrap().set_index_value(42);
        body.edge_set_aux_data(edges[0], Some(shared)).unwrap();
        body.edge_set_aux_data(edges[1], Some(shared)).unwrap();
        body.edge_set_aux_data(edges[1], Some(shared)).unwrap();
        body.edge_set_aux_data(edges[2], Some(single)).unwrap();
        for value in [normal, Vec3::X, Vec3::ZERO] {
            body.vertex_add_face_normal(vertex, value).unwrap();
        }
        if name != "original" {
            let placement = if name == "rotate" { rotation.clone() } else { Axis2Placement::default() };
            transform(k, &mut body, &placement, scale);
            assert_eq!(body.aux_data(shared).unwrap().index_value(), 1);
        }
        let mut row = Vec::new();
        for id in [shared, single, free] {
            let data = body.aux_data(id).unwrap();
            row.extend([data.num_users() as f64, data.normal.x, data.normal.y, data.normal.z, data.uv.x, data.uv.y]);
        }
        for &value in body.vertex_normals(vertex).unwrap() {
            row.extend([value.x, value.y, value.z]);
        }
        super::row(&format!("polygon-corners-{name}"), row);

        body.edge_set_aux_data(edges[0], None).unwrap();
        assert_eq!(body.aux_data(shared).unwrap().num_users(), 1);
        body.edge_set_aux_data(edges[1], None).unwrap();
        assert!(body.aux_data(shared).is_err());
    }
}

fn lifted_edge_queries(k: &Kernel) {
    let mut owner = Brep::new();
    let shell = owner.add_shell_record(Shell::default()).unwrap();
    let source = owner.add_face_record(Face::new(shell)).unwrap();
    let mut row = Vec::new();
    for (start, end) in [
        ([0., 0., 0.], [1., 0., 0.]), ([0., 0., 0.], [0., 1., 0.]),
    ] {
        let (mut body, face, edge) = parameter_polygon(k, start, end);
        assert!(body.edge_is_degenerate(k, edge, Some(0.5)).is_err());
        owner.face_mut(source).unwrap().surface = None;
        let unresolved = body.edge_is_degenerate_with_owner(k, edge, Some(0.5), |_| Some((&owner, source))).unwrap();
        owner.face_mut(source).unwrap().surface = Some(Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y,
            Vec2::new(0.25, 1.), &Extent2d::from_bounds(0., 0., 1., 1.))));
        let lifted = body.edge_is_degenerate_with_owner(k, edge, Some(0.5), |_| Some((&owner, source))).unwrap();
        assert_eq!(body.face_original_face(face).unwrap(), Some(ObjectKey(7)));
        body.set_ok_back_ptrs(false);
        let no_back_ptr = body.edge_is_degenerate_with_owner(k, edge, Some(0.5), |_| panic!("disabled back pointer")).unwrap();
        row.extend([f64::from(unresolved), f64::from(lifted), f64::from(no_back_ptr)]);
    }
    super::row("polygon-uv-edge-plane", row);

    let domain = Extent2d::from_bounds(0., -90., 360., 90.);
    let sphere = Surface::from(Sphere::new(k, Vec3::ZERO, Vec3::X, Vec3::Y, domain, 2., Default::default()).unwrap());
    let real_domain = sphere.natural_uv_domain_with_nurb(k).unwrap();
    assert_eq!(real_domain.min(), Vec2::new(0., 0.));
    assert_eq!(real_domain.max(), Vec2::new(1., 1.));
    owner.face_mut(source).unwrap().surface = Some(sphere);
    let mut row = Vec::new();
    for (u0, v0, u1, v1) in [
        (0., 1., 1., 1.), (1., 0., 0., 0.), (0., 0.5, 1., 0.5), (0., 0.999, 1., 0.999),
        (0.125, 1., 0.375, 1.), (0., 0.5, 0.25, 0.5), (0., 0.25, 0., 0.75),
    ] {
        let (body, _, edge) = parameter_polygon(k, [u0, v0, 0.], [u1, v1, 0.]);
        row.push(f64::from(body.edge_is_degenerate_with_owner(k, edge, Some(1e-8), |_| Some((&owner, source))).unwrap()));
    }
    super::row("polygon-uv-edge-sphere", row);

    let mut row = Vec::new();
    for (u0, v0, u1, v1, offset) in [
        (0., 0., 1., 0., 2.), (1., 1., 0., 1., 2.), (0., 0.5, 1., 0.5, 2.),
        (0., 0.5, 1., 0.5, 0.5), (0.25, 0., 0.75, 0., 2.), (0., 0.5, 0.5, 0.5, 2.),
    ] {
        let controls = vec![vec![CPoint::new(offset, 0., 0., NOW), CPoint::new(offset, 1., 0., NOW)],
            vec![CPoint::new(offset, 0., 0., NOW), CPoint::new(offset + 2., 1., 0., NOW)],
            vec![CPoint::new(offset, 0., 0., NOW), CPoint::new(offset, 1., 0., NOW)]];
        for swap in [false, true] {
            let (controls, du, dv, ku, kv) = if swap {
                ((0..2).map(|j| (0..3).map(|i| controls[i][j]).collect()).collect(), 1, 2,
                    vec![0., 0., 1., 1.], vec![0., 0., 0., 1., 1., 1.])
            } else {
                (controls.clone(), 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])
            };
            let net = srf_basic::Surface::new(controls, du, dv, ku, kv).unwrap();
            owner.face_mut(source).unwrap().surface = Some(Surface::from(BSplineSurface::from_nurb(net, false)));
            let (start, end) = if swap { ([v0, u0, 0.], [v1, u1, 0.]) } else { ([u0, v0, 0.], [u1, v1, 0.]) };
            let (body, _, edge) = parameter_polygon(k, start, end);
            row.push(f64::from(body.edge_is_degenerate_with_owner(k, edge, Some(1e-8), |_| Some((&owner, source))).unwrap()));
        }
    }
    super::row("polygon-uv-edge-spline", row);
}

fn parameter_polygon(k: &Kernel, start: [f64; 3], end: [f64; 3]) -> (PolyBrep, PolyFaceId, PolyEdgeId) {
    let mut body = make_poly(k, &[start, end, [1., 1., 0.]], &[(0, &[&[0, 1, 2]])], 1, &[0], &[]);
    let face = body.poly_faces(None).unwrap()[0];
    let edge = body.face_poly_edges(face).unwrap()[0];
    body.face_set_original_face(face, Some(ObjectKey(7)), false, None).unwrap();
    body.set_ok_back_ptrs(true);
    (body, face, edge)
}

fn loop_queries(k: &Kernel) {
    let vertices = [[0., 0., 0.], [2., 0., 2.], [2., 2., 2.], [0., 2., 0.],
        [0.75, 0.75, 0.75], [0.75, 1.25, 0.75], [1.25, 1.25, 1.25], [1.25, 0.75, 1.25]];
    let mut body = make_poly(k, &vertices, &[(0, &[&[0, 1, 2, 3], &[4, 5, 6, 7]]),
        (0, &[&[0, 1, 2, 3]]), (0, &[&[4, 5, 6, 7]])], 1, &[0], &[]);
    let faces = body.poly_faces(None).unwrap();
    let loops = body.face_poly_loops(faces[0]).unwrap();
    let composite = body.add_cpoly_face(faces[1]).unwrap();
    body.cpoly_add_poly_face(composite, faces[2], false).unwrap();
    let empty = body.add_cpoly_face(faces[2]).unwrap();
    body.cpoly_remove_poly_face(empty, faces[2]).unwrap();
    for (name, point) in [
        ("interior", [0.5, 0.5, 0.5]), ("hole", [1., 1., 1.]), ("rim", [0.75, 1., 0.75]),
        ("projection", [-0.00005, 0.5, 1.]), ("offset", [0., 1., 1.]), ("outside", [4., 1., 4.]),
    ] {
        let point = Vec3::from_array(point);
        let mut row = Vec::new();
        for work_in_3d in [false, true] {
            for &lp in &loops {
                row.push(body.loop_contains_point(k, lp, point, 1e-5, work_in_3d).unwrap() as i32 as f64);
            }
            for face in [faces[0], composite, empty] {
                row.push(f64::from(body.face_point_in_polygon(k, face, point, work_in_3d).unwrap()));
            }
        }
        super::row(&format!("polygon-loop-{name}"), row);
    }

    let vertices = [[0., 0., 0.], [2., 0., 0.], [2., 2., 0.], [0., 2., 0.], [-1., 1., 0.]];
    let mut strut = make_poly(k, &vertices, &[(0, &[&[0, 1, 2, 3, 0, 4]])], 1, &[0], &[]);
    let face = strut.poly_faces(None).unwrap()[0];
    let lp = strut.face_poly_loops(face).unwrap()[0];
    super::row("polygon-loop-strut", [Vec3::new(-0.5, 0.5, 0.), Vec3::new(1., 1., 0.), Vec3::new(0., 1., 0.)]
        .map(|point| strut.loop_contains_point(k, lp, point, 1e-5, true).unwrap() as i32 as f64));

    let mut flat = make_poly(k, &[[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]], &[(0, &[&[0, 1, 2]])], 1, &[0], &[]);
    let face = flat.poly_faces(None).unwrap()[0];
    let lp = flat.face_poly_loops(face).unwrap()[0];
    super::row("polygon-loop-collinear", [false, true]
        .map(|spatial| flat.loop_contains_point(k, lp, Vec3::new(1., 0., 0.), 1e-5, spatial).unwrap() as i32 as f64));
}

fn edge_queries(k: &Kernel) {
    let mut body = make_poly(k, &[[0., 0., 0.], [0.125, 0., 0.], [0.125, 0.25, 0.125]], &[(0, &[&[0, 1, 2]])], 1, &[0], &[]);
    for (vertex, tolerance) in body.poly_vertices().into_iter().zip([0.03125, 0.09375, 0.0]) {
        body.vertex_set_tolerance(vertex, tolerance, false).unwrap();
    }
    let edges = body.poly_edges(None).unwrap();
    for (&edge, tolerance) in edges.iter().zip([0.00390625, 0.015625, 0.25]) {
        body.edge_set_tolerance(edge, tolerance).unwrap();
    }
    let mut row = Vec::new();
    for &edge in &edges {
        let bounds = body.edge_bounding_box(edge).unwrap();
        let (min, max) = (bounds.min(), bounds.max());
        row.extend([f64::from(body.edge_is_2d_or_zero(edge).unwrap()),
            f64::from(body.edge_is_degenerate(k, edge, None).unwrap()),
            f64::from(body.edge_is_degenerate(k, edge, Some(0.0625)).unwrap()),
            min.x, min.y, min.z, max.x, max.y, max.z]);
    }
    transform(k, &mut body, &Axis2Placement::default(), Vec3::new(2., 3., 4.));
    row.extend(edges.iter().map(|&edge| body.edge_tolerance(edge).unwrap()));
    super::row("polygon-edge-spatial", row);

    let mut row = Vec::new();
    for (end, point) in [
        ([2., 0., 0.], [0.5, 0.25, 0.]), ([2., 0., 0.], [-0.25, 0., 0.]), ([2., 0., 0.], [2.5, 0., 0.]),
        ([2., 0., 0.], [1., 0., 0.5]), ([0., 0., 0.], [0., 0.125, 0.]), ([1e-13, 0., 0.], [0.125, 0., 0.]),
    ] {
        let result = is_point_on_segment(Vec3::ZERO, Vec3::from_array(end), Vec3::from_array(point), 0.25).unwrap();
        row.extend([f64::from(result.on), result.parameter, result.distance]);
    }
    super::row("polygon-segment-witnesses", row);
}

fn composite_queries(k: &Kernel, body: &mut PolyBrep) {
    let faces = body.poly_faces(None).unwrap();
    let edges = body.poly_edges(None).unwrap();
    let vertices = body.poly_vertices();
    for (index, &vertex) in vertices.iter().enumerate() {
        body.vertex_set_tolerance(vertex, (index + 1) as f64 * 0.000125, false).unwrap();
    }
    let bounds = body.vertex_bounding_box(vertices[0]).unwrap();
    let (min, max) = (bounds.min(), bounds.max());
    super::row("polygon-vertex-bound", [min.x, min.y, min.z, max.x, max.y, max.z]);
    composite_geometry_row("single", k, body, faces[0]);

    let first = body.add_cpoly_face(faces[0]).unwrap();
    body.cpoly_add_poly_face(first, faces[2], false).unwrap();
    body.cpoly_add_poly_face(first, faces[3], false).unwrap();
    body.cpoly_add_poly_face(first, faces[2], false).unwrap();
    body.cpoly_add_poly_face(first, faces[0], true).unwrap();
    let second = body.add_cpoly_face(faces[2]).unwrap();
    assert!(body.cpoly_add_poly_face(first, second, false).is_err());
    let groups = body.cpoly_faces();
    assert_eq!(groups, [first, second]);
    super::row("polygon-composite-initial", composite_membership_row(body, &faces, &edges, &groups, first));
    composite_geometry_row("initial", k, body, first);

    body.cpoly_remove_poly_face(first, faces[1]).unwrap();
    body.cpoly_remove_poly_face(first, faces[0]).unwrap();
    body.cpoly_remove_poly_face(second, faces[2]).unwrap();
    super::row("polygon-composite-removed", composite_membership_row(body, &faces, &edges, &groups, first));
    super::row("polygon-composite-empty", composite_membership_row(body, &faces, &edges, &groups, second));
    composite_geometry_row("removed", k, body, first);
    let extent = body.face_bounding_box(second).unwrap();
    let (normal, degenerate) = body.face_normal(k, second, false, false).unwrap();
    let (center, radius) = body.face_compute_sphere_bound(second, true).unwrap();
    assert!(extent.min().x > extent.max().x && normal.length_squared() > 1.1 && !degenerate);
    assert!(center.x.is_nan() && radius == 0.0);

    transform(k, body, &Axis2Placement::default(), Vec3::new(-2., 3., 4.));
    composite_geometry_row("transformed", k, body, first);

    body.cpoly_add_poly_face(first, faces[2], false).unwrap();
    body.cpoly_add_poly_face(second, faces[2], false).unwrap();
    let third = body.add_cpoly_face(faces[1]).unwrap();
    body.cpoly_remove_poly_face(third, faces[1]).unwrap();
    body.delete_face(first).unwrap();
    body.delete_face(third).unwrap();
    assert_eq!(body.face_cpoly_face(faces[1]).unwrap(), Some(third));
    assert!(body.cpoly_faces_of_composite(first).is_err());
    let fourth = body.add_cpoly_face(faces[3]).unwrap();
    let all = [first, second, third, fourth];
    let live = body.cpoly_faces();
    let mut row: Vec<_> = live.iter().map(|id| all.iter().position(|candidate| candidate == id).unwrap() as f64).collect();
    row.extend(faces.iter().map(|&face| body.face_cpoly_face(face).unwrap().filter(|id| live.contains(id))
        .map_or(-1., |id| all.iter().position(|&candidate| candidate == id).unwrap() as f64)));
    row.extend(body.cpoly_faces_of_composite(second).unwrap().iter()
        .map(|member| faces.iter().position(|face| face == member).unwrap() as f64));
    super::row("polygon-composite-delete", row);
}

fn composite_membership_row(body: &PolyBrep, faces: &[PolyFaceId], edges: &[PolyEdgeId],
    groups: &[PolyFaceId], composite: PolyFaceId) -> Vec<f64> {
    let members = body.cpoly_faces_of_composite(composite).unwrap();
    let uses = body.face_poly_edges(composite).unwrap();
    let mut values = vec![groups.len() as f64, members.len() as f64, uses.len() as f64];
    values.extend(members.iter().map(|member| faces.iter().position(|face| face == member).unwrap() as f64));
    values.extend(uses.iter().map(|edge| edges.iter().position(|id| id == edge).unwrap() as f64));
    values.extend(faces.iter().map(|&face| body.face_cpoly_face(face).unwrap()
        .map_or(-1.0, |group| groups.iter().position(|&id| id == group).unwrap() as f64)));
    values
}

fn composite_geometry_row(name: &str, k: &Kernel, body: &mut PolyBrep, face: PolyFaceId) {
    let extent = body.face_bounding_box(face).unwrap();
    let (min, max) = (extent.min(), extent.max());
    let (normal, degenerate) = body.face_normal(k, face, true, false).unwrap();
    let (center, radius) = body.face_compute_sphere_bound(face, true).unwrap();
    super::row(&format!("polygon-bound-{name}"), [min.x, min.y, min.z, max.x, max.y, max.z,
        normal.x, normal.y, normal.z, f64::from(degenerate), center.x, center.y, center.z, radius]);
}

fn make_poly(k: &Kernel, points: &[[f64; 3]], faces: &[(usize, &[&[usize]])], region_count: usize,
    shell_regions: &[usize], orders: &[&[usize]]) -> PolyBrep {
    let mut body = PolyBrep::new(k, 1e-5);
    let regions: Vec<_> = (0..region_count).map(|_| body.add_region().unwrap()).collect();
    let shells: Vec<_> = shell_regions.iter().map(|&r| body.add_shell(regions[r]).unwrap()).collect();
    let vertices: Vec<_> = points.iter().map(|p| body.add_vertex(k, Vec3::from_array(*p), 1e-5).unwrap()).collect();
    let mut uses = Vec::new();
    let mut radial = std::collections::BTreeMap::<_, Vec<_>>::new();
    for &(shell, rings) in faces {
        let face = body.add_face(k, shells[shell], 1e-5, None).unwrap();
        for &ring in rings {
            let lp = body.start_poly_edge_loop(face).unwrap();
            for i in 0..ring.len() {
                let a = ring[i];
                let b = ring[(i + 1) % ring.len()];
                let edge = body.add_poly_edge(k, lp, 1e-5, Vec3::from_array(points[a]), Vec3::from_array(points[b]),
                    vertices[a]).unwrap();
                uses.push(edge);
                radial.entry((a.min(b), a.max(b))).or_default().push(edge);
            }
            body.finish_poly_edge_loop(lp).unwrap();
        }
    }
    for cycle in radial.values().filter(|cycle| cycle.len() > 1) {
        body.link_radials(cycle).unwrap();
    }
    for order in orders {
        body.link_radials(&order.iter().map(|&index| uses[index]).collect::<Vec<_>>()).unwrap();
    }
    body
}

fn record_copy(name: &str, k: &Kernel, body: &mut PolyBrep) {
    let copy = body.copy(k, None).unwrap();
    let original = topology(body);
    let cloned = topology(&copy);
    assert_eq!(original, cloned);
    super::row(&format!("polygon-topology-{name}"), cloned);
}

fn topology(body: &PolyBrep) -> Vec<f64> {
    let vertices = body.poly_vertices();
    let faces = body.poly_faces(None).unwrap();
    let edges = body.poly_edges(None).unwrap();
    let regions = body.poly_regions();
    let shells = body.poly_shells().unwrap();
    let edge_index = |id: PolyEdgeId| edges.iter().position(|&e| e == id).unwrap() as f64;
    let mut row = vec![vertices.len() as f64, faces.len() as f64, edges.len() as f64,
        regions.len() as f64, shells.len() as f64, f64::from(poly_brep_is_manifold_solid(body).unwrap())];
    for &region in &regions {
        let list = body.region_poly_shells(region).unwrap();
        row.push(list.len() as f64);
        row.extend(list.iter().map(|s| shells.iter().position(|id| id == s).unwrap() as f64));
    }
    for &shell in &shells {
        let list = body.shell_poly_faces(shell).unwrap();
        row.push(list.len() as f64);
        row.extend(list.iter().map(|f| faces.iter().position(|id| id == f).unwrap() as f64));
    }
    for &vertex in &vertices {
        let point = body.vertex_point(vertex).unwrap();
        let mut list = body.vertex_starting_poly_edges(vertex).unwrap().into_iter().map(edge_index).collect::<Vec<_>>();
        list.sort_by(f64::total_cmp);
        row.extend([point.x, point.y, point.z, list.len() as f64]);
        row.extend(list);
    }
    for &edge in &edges {
        let face = body.edge_poly_face(edge).unwrap().unwrap();
        let lp = body.edge_poly_loop(edge).unwrap().unwrap();
        let start = body.edge_start_poly_vertex(edge).unwrap().unwrap();
        let end = body.edge_end_poly_vertex(edge).unwrap().unwrap();
        let links = body.edge_links(edge).unwrap();
        row.extend([faces.iter().position(|&f| f == face).unwrap() as f64,
            body.face_poly_loops(face).unwrap().iter().position(|&l| l == lp).unwrap() as f64,
            vertices.iter().position(|&v| v == start).unwrap() as f64, vertices.iter().position(|&v| v == end).unwrap() as f64,
            edge_index(body.edge_ccw_poly_edge(edge).unwrap().unwrap()), edge_index(body.edge_cw_poly_edge(edge).unwrap().unwrap()),
            if links.next_radial == edge { -1. } else { edge_index(links.next_radial) },
            if links.last_radial == edge { -1. } else { edge_index(links.last_radial) }]);
    }
    row
}

fn holed_prism(k: &Kernel) {
    let xy = [[0., 0.], [6., 0.], [6., 4.], [0., 4.], [2., 1.], [4., 1.], [4., 3.], [2., 3.]];
    let points: Vec<_> = [0., 2.].into_iter().flat_map(|z| xy.map(|[x, y]| [x, y, z])).collect();
    let rings: &[(usize, &[&[usize]])] = &[
        (0, &[&[0, 3, 2, 1], &[4, 5, 6, 7]]),
        (0, &[&[8, 9, 10, 11], &[12, 15, 14, 13]]),
        (0, &[&[0, 1, 9, 8]]), (0, &[&[1, 2, 10, 9]]),
        (0, &[&[2, 3, 11, 10]]), (0, &[&[3, 0, 8, 11]]),
        (0, &[&[5, 4, 12, 13]]), (0, &[&[6, 5, 13, 14]]),
        (0, &[&[7, 6, 14, 15]]), (0, &[&[4, 7, 15, 12]]),
    ];
    let mut body = make_poly(k, &points, rings, 1, &[0], &[]);
    let faces = body.poly_faces(None).unwrap();
    let ones = [[1., 2., 2.], [3., 2., 2.], [2., 2., 2.], [7., 2., 2.]];
    let contains = ones.map(|point| f64::from(body.face_point_in_polygon(k, faces[1], Point3::from_array(point), true).unwrap()));
    let (normal, _) = body.face_normal(k, faces[1], false, true).unwrap();
    let deviation = body.face_max_deviation(faces[1]).unwrap();
    let signed = poly_brep_compute_volume(k, &mut body).unwrap();
    let mass = poly_brep_compute_mass_properties(k, &mut body, 1.5, Point3::ZERO).unwrap();
    let mut all_points = Vec::new();
    let bound = body.calculate_bounding_box(false, Some(&mut all_points), false, None).unwrap().normal_box;
    let (low, high) = (bound.min(), bound.max());
    super::row("polygon-topology-holed-prism", [f64::from(poly_brep_is_manifold_solid(&body).unwrap()),
        normal.x, normal.y, normal.z, deviation, low.x, low.y, low.z, high.x, high.y, high.z, signed,
        mass.area, mass.volume, mass.mass, mass.centroid.x, mass.centroid.y, mass.centroid.z,
        mass.moments_of_inertia.x, mass.moments_of_inertia.y, mass.moments_of_inertia.z,
        mass.products_of_inertia.x, mass.products_of_inertia.y, mass.products_of_inertia.z].into_iter().chain(contains));

    transform(k, &mut body, &Axis2Placement::default(), Vec3::new(-2., 3., 4.));
    let signed = poly_brep_compute_volume(k, &mut body).unwrap();
    let mass = poly_brep_compute_mass_properties(k, &mut body, 1.5, Point3::ZERO).unwrap();
    super::row("polygon-transform-prism", [signed, mass.area, mass.volume, mass.mass, mass.centroid.x, mass.centroid.y,
        mass.centroid.z, mass.moments_of_inertia.x, mass.moments_of_inertia.y, mass.moments_of_inertia.z,
        mass.products_of_inertia.x, mass.products_of_inertia.y, mass.products_of_inertia.z]);
}

fn normals_and_transforms(k: &Kernel) {
    let warped = [[0., 0., 0.], [2., 0., 0.], [2., 1., 0.25], [0., 1., 0.]];
    let flat = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
    let crossed = [[0., 0., 0.], [1., 1., 0.], [0., 1., 0.], [1., 0., 0.]];
    let collinear = [[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]];
    let holed = [[0., 0., 0.], [4., 0., 0.], [4., 4., 0.4], [0., 4., 0.],
        [1., 1., 0.], [1., 3., 0.], [3., 3., 0.1], [3., 1., 0.]];
    for (name, points, loops) in [
        ("triangle", &flat[..3], &[&[0, 1, 2][..]][..]),
        ("warped", &warped[..], &[&[0, 1, 2, 3][..]][..]),
        ("crossed", &crossed[..], &[&[0, 1, 2, 3][..]][..]),
        ("collinear", &collinear[..], &[&[0, 1, 2][..]][..]),
        ("holed", &holed[..], &[&[0, 1, 2, 3][..], &[4, 5, 6, 7][..]][..]),
    ] {
        let mut body = make_poly(k, points, &[(0, loops)], 1, &[0], &[]);
        super::row(&format!("polygon-face-normal-{name}"), normal_row(k, &mut body));
    }
    for (name, placement, scale) in [
        ("rigid", Axis2Placement::new(Point3::new(2., -1., 4.), Vec3::Z, Vec3::Y), Vec3::new(1., 1., 1.)),
        ("reflect", Axis2Placement::default(), Vec3::new(-2., 3., 4.)),
        ("rotated-scale", Axis2Placement::new(Point3::new(2., -1., 4.), Vec3::Z, Vec3::Y), Vec3::new(2., 0.5, 3.)),
        ("flatten", Axis2Placement::default(), Vec3::new(2., 3., 0.)),
        ("collapse", Axis2Placement::default(), Vec3::new(0., 0., 2.)),
    ] {
        let mut body = make_poly(k, &warped, &[(0, &[&[0, 1, 2, 3]])], 1, &[0], &[]);
        let before = body.poly_edges(None).unwrap().iter().map(|&edge| body.edge_links(edge).unwrap()).collect::<Vec<_>>();
        transform(k, &mut body, &placement, scale);
        let after = body.poly_edges(None).unwrap().iter().map(|&edge| body.edge_links(edge).unwrap()).collect::<Vec<_>>();
        assert_eq!(before, after);
        let row = normal_row(k, &mut body);
        let face = body.poly_faces(None).unwrap()[0];
        super::row(&format!("polygon-transform-{name}"), row.into_iter().chain([body.face_tolerance(face).unwrap()])
            .chain(body.poly_points().unwrap().into_iter().flat_map(|p| [p.x, p.y, p.z])));
    }
}

fn normal_row(k: &Kernel, body: &mut PolyBrep) -> [f64; 6] {
    let face = body.poly_faces(None).unwrap()[0];
    let (normal, degenerate) = body.face_normal(k, face, true, false).unwrap();
    let deviation = body.face_max_deviation(face).unwrap();
    [f64::from(normal.length_squared() < 1.1), f64::from(degenerate), normal.x, normal.y, normal.z, deviation]
}

fn transform(k: &Kernel, body: &mut PolyBrep, placement: &Axis2Placement, scale: Vec3) {
    let mut records = NotifyRecords::new();
    let mut attributes = AttributeStore::new();
    let mut caches: CacheStore<()> = CacheStore::new();
    let mut env = PolyNotifyEnv {
        records: &mut records, attributes: &mut attributes, caches: &mut caches, context: None,
        this: ObjectRef { type_code: PolyObjectKind::Brep.type_code(), key: ObjectKey(1) },
    };
    body.transform(k, &mut env, placement, Some(scale)).unwrap();
}
