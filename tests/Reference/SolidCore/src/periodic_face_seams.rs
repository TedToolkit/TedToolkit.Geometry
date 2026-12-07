use solidcore::{
    Brep, Kernel, Point3,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}, line::Line},
    geom::{extent1d::Extent1d, tol::USE_DEFAULT},
    intersect::point_class::PointClassType,
    nurbs::{b_spline_surface::SurfParamType, b_spline_surface_n_lib::p2::OrientType},
    primitive::api_primitives::{create_box, create_cylinder, create_cylinder_surface, create_torus, create_torus_surface},
    surface::surface::Surface,
    topology::{brep::{p1::HealLoopHandle, p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}},
        brep_cache::{CacheObject, arena_identity}, edge::face_on_both_sides,
        face::p4::{BrepSeamObjects, HasSeamProblemOptions, has_seam_problem_in_brep_mut, upward_loopuses},
        trimming_tools::split_at_seams},
};

pub(super) fn capture(k: &mut Kernel) {
    let mut box_ = create_box(k, Point3::ZERO, 2., 3., 4.).unwrap();
    let f = box_.face_list()[0];
    observe_validation(k, &mut box_, f, "plane");
    let mut full_cylinder = create_cylinder(k, Point3::ZERO, 2., 4.).unwrap();
    let f = full_cylinder.face_list().iter().copied().find(|&id| {
        let surface = full_cylinder.face(id).unwrap().surface.as_ref().unwrap();
        surface.is_periodic(k, &surface.natural_uv_domain_with_nurb(k).unwrap(), SurfParamType::U).unwrap()
    }).unwrap();
    observe_validation(k, &mut full_cylinder, f, "full-cylinder");
    let mut full_torus = create_torus(k, Point3::ZERO, 5., 1.).unwrap();
    let f = full_torus.face_list()[0];
    observe_validation(k, &mut full_torus, f, "full-torus");
    for (name, offset) in [("near", 0.00001), ("separated", 0.1)] {
        let surface = Surface::from(create_cylinder_surface(k, Point3::ZERO, 2., 4.).unwrap());
        let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
        let (curves, orientations) = cylinder_rectangle(k, offset, 45., 1., 3., false);
        let input = FaceCurvesInput { loops: vec![4], curves_3d: Some(curves), orientations, ..Default::default() };
        let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
        let region = body.infinite_region();
        let mut state = ArenaNotifyState::new(&body);
        let f = make_face_with_curves(k, &mut body, region, input, surface, &domain, OrientType::Same, None,
            &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
        observe_validation(k, &mut body, f, name);
    }
    for (name, origin) in [("centered", Point3::ZERO), ("translated", Point3::new(12., -8., 4.))] {
        let surface = Surface::from(create_torus_surface(k, origin, 5., 1.).unwrap());
        let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
        let point = Point3::new(origin.x, origin.y + 5., origin.z + 1.);
        let input = FaceCurvesInput { loops: vec![0], curves_3d: Some(vec![]), loop_points: vec![point], ..Default::default() };
        let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
        let region = body.infinite_region();
        let mut state = ArenaNotifyState::new(&body);
        let face = make_face_with_curves(k, &mut body, region, input, surface, &domain, OrientType::Same, None,
            &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
        if name == "centered" {
            observe_validation(k, &mut body.clone_standing_for_self().unwrap(), face, "point-loop-torus");
        }
        assert_eq!(body.edge_list().len(), 0);
        let added = split_at_seams(k, &mut body, face).unwrap();
        body.refresh_cached_topology();
        let loops = upward_loopuses(&body, face, false, None).unwrap();
        let mut row = vec![added.len() as f64, body.face_list().len() as f64, body.vertex_list().len() as f64,
            body.edge_list().len() as f64, loops.len() as f64];
        row.extend(body.edge_list().iter().map(|&e| body.edge(e).unwrap().edgeuses.len() as f64 / 2.));
        super::super::row(&format!("periodic-face-seams-{name}"), row);
        if name == "centered" {
            super::super::row("periodic-edge-sides-torus", body.edge_list().iter()
                .map(|&e| u8::from(face_on_both_sides(&body, e, face).unwrap()) as f64));
        }
    }
    for hole in ["none", "positive", "negative", "crossing", "two-crossing", "mixed", "touching", "touching-negative"] {
        crossed_cylinder(k, hole);
    }
    concave_cylinder(k, false, false);
    concave_cylinder(k, true, false);
    concave_cylinder(k, false, true);
    torus_crossing_both_seams(k, false, false, None);
    torus_crossing_both_seams(k, true, false, None);
    torus_crossing_both_seams(k, false, true, None);
    torus_crossing_both_seams(k, false, false, Some(false));
    torus_crossing_both_seams(k, false, false, Some(true));
}

fn concave_cylinder(k: &mut Kernel, at_vertices: bool, shelf: bool) {
    let surface = Surface::from(create_cylinder_surface(k, Point3::ZERO, 2., 4.).unwrap());
    let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
    let corners: &[(f64, f64)] = if shelf {
        &[(-45., 1.), (45., 1.), (45., 3.), (0., 3.), (0., 2.), (-45., 2.)]
    } else {
        &[(-45., 1.), (45., 1.), (45., 3.), (-45., 3.),
            (-45., 2.5), (15., 2.5), (15., 1.5), (-45., 1.5)]
    };
    let mut outline = vec![];
    for (i, &(u, z)) in corners.iter().enumerate() {
        outline.push((u, z));
        let (next_u, next_z) = corners[(i + 1) % corners.len()];
        if at_vertices && z == next_z && u * next_u < 0. {
            outline.push((0., z));
        }
    }
    let mut curves = vec![];
    let mut orientations = vec![];
    for i in 0..outline.len() {
        let (u0, z0) = outline[i];
        let (u1, z1) = outline[(i + 1) % outline.len()];
        if z0 == z1 {
            let span = Extent1d::from_min_max(f64::min(u0, u1), f64::max(u0, u1));
            let arc = Ellipse::new_circle(k, Point3::new(0., 0., z0),
                Point3::new(1., 0., 0.), Point3::new(0., 1., 0.), span, 2., &EllipseOptions::default()).unwrap();
            curves.push(Some(Curve::from(arc)));
            orientations.push(if u0 < u1 { OrientType::Same } else { OrientType::Opposite });
        } else {
            let (sin, cos) = u0.to_radians().sin_cos();
            let a = Point3::new(2. * cos, 2. * sin, z0);
            let b = Point3::new(2. * cos, 2. * sin, z1);
            curves.push(Some(Curve::from(Line::from_points(a, b, 3))));
            orientations.push(OrientType::Same);
        }
    }
    let input = FaceCurvesInput { loops: vec![curves.len()], curves_3d: Some(curves), orientations, ..Default::default() };
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let region = body.infinite_region();
    let mut state = ArenaNotifyState::new(&body);
    let face = make_face_with_curves(k, &mut body, region, input, surface, &domain, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
    if !shelf {
        observe_validation(k, &mut body.clone_standing_for_self().unwrap(), face,
            if at_vertices { "concave-vertices" } else { "concave" });
    }
    let added = split_at_seams(k, &mut body, face).unwrap();
    body.refresh_cached_topology();
    let mut sides: Vec<_> = body.face_list().iter().map(|&f| {
        let edges = solidcore::topology::face::p4::edges(&body, f, None, false, None).unwrap();
        edges.len()
    }).collect();
    sides.sort_unstable();
    let mut row = vec![added.len() as f64, body.face_list().len() as f64, body.vertex_list().len() as f64,
        body.edge_list().len() as f64];
    row.extend(sides.into_iter().map(|n| n as f64));
    let suffix = if shelf { "-shelf" } else if at_vertices { "-vertices" } else { "" };
    super::super::row(&format!("periodic-face-seams-concave-cylinder{suffix}"), row);
    super::super::row(&format!("periodic-face-seams-concave-spans{suffix}"), cylinder_shared_spans(k, &body).into_iter().flatten());
    if shelf {
        let retry = split_at_seams(k, &mut body, face);
        body.refresh_cached_topology();
        super::super::row("periodic-face-seams-retry-shelf", [u8::from(retry.is_ok()) as f64,
            retry.map_or(0, |faces| faces.len()) as f64, body.face_list().len() as f64, body.vertex_list().len() as f64,
            body.edge_list().len() as f64]);
        super::super::row("periodic-face-seams-retry-spans-shelf", cylinder_shared_spans(k, &body).into_iter().flatten());
    }
}

fn observe_validation(k: &mut Kernel, b: &mut Brep, face: solidcore::FaceId, name: &str) {
    let check = has_seam_problem_in_brep_mut::<HealLoopHandle>(k, b, face, HasSeamProblemOptions::default()).unwrap();
    let flag = |direction| match direction {
        SurfParamType::U => 1., SurfParamType::V => 2., SurfParamType::Both => 3., _ => 0.,
    };
    super::super::row(&format!("brep-face-seam-validation-{name}"),
        [flag(check.problem.crossed), flag(check.problem.missing), flag(check.problem.near_miss)]);
}

fn torus_crossing_both_seams(k: &mut Kernel, staggered: bool, holed: bool, retained_complement: Option<bool>) {
    let surface = Surface::from(create_torus_surface(k, Point3::ZERO, 5., 1.).unwrap());
    let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
    let sweep = |v: f64, span| {
        let (sin, cos) = v.to_radians().sin_cos();
        Curve::from(Ellipse::new_circle(k, Point3::new(0., 0., sin),
            Point3::new(1., 0., 0.), Point3::new(0., 1., 0.), span, 5. + cos, &EllipseOptions::default()).unwrap())
    };
    let tube = |u: f64, span| {
        let (sin, cos) = u.to_radians().sin_cos();
        let center = Point3::new(5. * cos, 5. * sin, 0.);
        let a = Point3::new(cos, sin, 0.);
        let b = Point3::new(0., 0., 1.);
        Curve::from(Ellipse::new_circle(k, center, a, b, span, 1., &EllipseOptions::default()).unwrap())
    };
    let outline: &[(f64, f64)] = if let Some(complement) = retained_complement {
        if complement { &[(45., 45.), (45., 90.), (90., 90.), (90., 45.)] }
        else { &[(45., 45.), (90., 45.), (90., 90.), (45., 90.)] }
    } else if staggered {
        &[(-45., -45.), (-15., -45.), (-15., 15.), (45., 15.), (45., 45.), (-45., 45.)]
    } else {
        &[(-45., -45.), (45., -45.), (45., 45.), (-45., 45.)]
    };
    let inner = [(15., 15.), (15., 30.), (30., 30.), (30., 15.)];
    let mut outlines = vec![outline];
    if holed {
        outlines.push(&inner);
    }
    let mut curves = vec![];
    let mut orientations = vec![];
    let mut loops = vec![];
    for outline in outlines {
        loops.push(outline.len());
        for i in 0..outline.len() {
            let (u0, v0) = outline[i];
            let (u1, v1) = outline[(i + 1) % outline.len()];
            let (from, to) = if v0 == v1 { (u0, u1) } else { (v0, v1) };
            let span = Extent1d::from_min_max(from.min(to), from.max(to));
            curves.push(Some(if v0 == v1 { sweep(v0, span) } else { tube(u0, span) }));
            orientations.push(if from < to { OrientType::Same } else { OrientType::Opposite });
        }
    }
    let input = FaceCurvesInput {
        loops, curves_3d: Some(curves), orientations, ..Default::default()
    };
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let region = body.infinite_region();
    let mut state = ArenaNotifyState::new(&body);
    let face = make_face_with_curves(k, &mut body, region, input, surface, &domain, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
    if let Some(complement) = retained_complement {
        observe_validation(k, &mut body, face, if complement { "torus-complement" } else { "torus-local-patch" });
        return;
    }
    let check = has_seam_problem_in_brep_mut::<HealLoopHandle>(k, &mut body, face, HasSeamProblemOptions::default()).unwrap();
    let both = check.problem.crossed == SurfParamType::Both;
    let split = split_at_seams(k, &mut body, face);
    body.refresh_cached_topology();
    let suffix = if staggered { "-staggered" } else if holed { "-holed" } else { "" };
    let mut row = vec![u8::from(both) as f64, u8::from(split.is_ok()) as f64,
        split.map_or(0, |list| list.len()) as f64, body.face_list().len() as f64, body.vertex_list().len() as f64,
        body.edge_list().len() as f64];
    if holed {
        let mut counts: Vec<_> = body.face_list().iter().map(|&f| upward_loopuses(&body, f, false, None).unwrap().len()).collect();
        counts.sort_unstable();
        row.extend(counts.into_iter().map(|n| n as f64));
    }
    super::super::row(&format!("periodic-face-seams-both-axes{suffix}"), row);
    let mut incidence = std::collections::HashMap::new();
    let mut lengths = vec![];
    for &id in body.edge_list() {
        let edge = body.edge(id).unwrap();
        if edge.edgeuses.len() == 4 {
            for &vertex in &edge.vertices {
                *incidence.entry(vertex).or_insert(0) += 1;
            }
            let curve = edge.curve.as_ref().unwrap();
            let chord_sum = |steps: usize| {
                let mut previous = curve.evaluate_point(k, edge.interval.min()).unwrap();
                let mut length = 0.;
                for i in 1..=steps {
                    let t = (edge.interval.max() - edge.interval.min()).mul_add(i as f64 / steps as f64, edge.interval.min());
                    let point = curve.evaluate_point(k, t).unwrap();
                    length += (point - previous).length();
                    previous = point;
                }
                length
            };
            lengths.push((4. * chord_sum(1024) - chord_sum(512)) / 3.);
        }
    }
    lengths.sort_by(f64::total_cmp);
    let mut geometry = vec![incidence.values().copied().max().unwrap_or(0) as f64, lengths.len() as f64];
    geometry.extend(lengths);
    super::super::row(&format!("periodic-face-seams-both-axes-geometry{suffix}"), geometry);
}

fn crossed_cylinder(k: &mut Kernel, hole: &str) {
    let surface = Surface::from(create_cylinder_surface(k, Point3::ZERO, 2., 4.).unwrap());
    let domain = surface.natural_uv_domain_with_nurb(k).unwrap();
    let (mut curves, mut orientations) = cylinder_rectangle(k, -45., 45., 1., 3., false);
    let mut loops = vec![4];
    let holes: &[(f64, f64, f64, f64)] = match hole {
        "positive" => &[(15., 30., 1.5, 2.5)],
        "negative" => &[(-30., -15., 1.5, 2.5)],
        "crossing" => &[(-30., 15., 1.5, 2.5)],
        "two-crossing" => &[(-30., 15., 1.25, 1.75), (-30., 15., 2.25, 2.75)],
        "mixed" => &[(-30., 15., 1.25, 1.75), (-30., 15., 2.25, 2.75), (25., 35., 1.5, 2.5)],
        "touching" => &[(0., 30., 1.5, 2.5)],
        "touching-negative" => &[(-30., 0., 1.5, 2.5)],
        _ => &[],
    };
    for &(u0, u1, z0, z1) in holes {
        let (inner, directions) = cylinder_rectangle(k, u0, u1, z0, z1, true);
        curves.extend(inner);
        orientations.extend(directions);
        loops.push(4);
    }
    let input = FaceCurvesInput {
        loops, curves_3d: Some(curves), orientations, ..Default::default()
    };
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    let region = body.infinite_region();
    let mut state = ArenaNotifyState::new(&body);
    let face = make_face_with_curves(k, &mut body, region, input, surface.clone(), &domain, OrientType::Same, None,
        &|f| arena_identity(CacheObject::Face(f)), &mut state.env(None)).unwrap().face.unwrap();
    if hole == "none" {
        let check = has_seam_problem_in_brep_mut::<HealLoopHandle>(k, &mut body, face, HasSeamProblemOptions::default()).unwrap();
        let geom = BrepSeamObjects::new(k, &body, face).unwrap();
        assert!(check.class_u.is_crossed_by_edge(&geom).unwrap());
        let seam_curve = Curve::from(surface.create_seam_curve(k, SurfParamType::U, true).unwrap().unwrap());
        let mut stations: Vec<_> = check.class_u.intervals().iter().flat_map(|i| {
            [(i.interval.min(), &i.start), (i.interval.max(), &i.end)]
        }).filter(|(_, class)| class.point_class() == PointClassType::Edge).map(|(t, _)| t).collect();
        stations.sort_by(f64::total_cmp);
        stations.dedup_by(|a, b| (*a - *b).abs() < 1e-10);
        super::super::row("periodic-face-seams-spatial-stations", stations.into_iter().flat_map(|t| {
            let p = seam_curve.evaluate_point(k, t).unwrap();
            [p.x, p.y, p.z]
        }));
    }
    let added = split_at_seams(k, &mut body, face).unwrap();
    body.refresh_cached_topology();
    let mut counts: Vec<_> = body.edge_list().iter().map(|&e| body.edge(e).unwrap().edgeuses.len()).collect();
    counts.sort_unstable();
    let mut row = vec![added.len() as f64, body.face_list().len() as f64, body.vertex_list().len() as f64,
        body.edge_list().len() as f64];
    if hole != "none" {
        let mut loop_counts: Vec<_> = body.face_list().iter().map(|&f| upward_loopuses(&body, f, false, None).unwrap().len()).collect();
        loop_counts.sort_unstable();
        row.extend(loop_counts.into_iter().map(|n| n as f64));
        row.extend(counts.into_iter().map(|n| n as f64 / 2.));
        super::super::row(&format!("periodic-face-seams-hole-{hole}"), row);
        if matches!(hole, "crossing" | "two-crossing" | "mixed" | "touching" | "touching-negative") {
            super::super::row(&format!("periodic-face-seams-spans-{hole}"), cylinder_shared_spans(k, &body).into_iter().flatten());
        }
        if matches!(hole, "touching" | "touching-negative") {
            let retry = split_at_seams(k, &mut body, face);
            body.refresh_cached_topology();
            super::super::row(&format!("periodic-face-seams-retry-{hole}"), [u8::from(retry.is_ok()) as f64,
                retry.map_or(0, |faces| faces.len()) as f64, body.face_list().len() as f64, body.vertex_list().len() as f64,
                body.edge_list().len() as f64]);
            super::super::row(&format!("periodic-face-seams-retry-spans-{hole}"),
                cylinder_shared_spans(k, &body).into_iter().flatten());
        }
        return;
    }
    row.extend(counts.into_iter().map(|n| n as f64 / 2.));
    super::super::row("periodic-face-seams-crossed-cylinder", row);
    let seam = *body.edge_list().iter().find(|&&e| body.edge(e).unwrap().edgeuses.len() == 4).unwrap();
    super::super::row("periodic-edge-sides-crossed-cylinder", body.face_list().iter()
        .map(|&f| u8::from(face_on_both_sides(&body, seam, f).unwrap()) as f64));
}

fn cylinder_shared_spans(k: &Kernel, body: &Brep) -> Vec<[f64; 2]> {
    let mut seams: Vec<_> = body.edge_list().iter().filter_map(|&id| {
        let edge = body.edge(id).unwrap();
        if edge.edgeuses.len() != 4 {
            return None;
        }
        let curve = edge.curve.as_ref().unwrap();
        let interval = edge.interval;
        let a = curve.evaluate_point(k, interval.min()).unwrap().z;
        let b = curve.evaluate_point(k, interval.max()).unwrap().z;
        Some([a.min(b), a.max(b)])
    }).collect();
    seams.sort_by(|a, b| a[0].total_cmp(&b[0]));
    seams
}

fn cylinder_rectangle(k: &Kernel, u0: f64, u1: f64, z0: f64, z1: f64, clockwise: bool)
    -> (Vec<Option<Curve>>, Vec<OrientType>) {
    let span = Extent1d::from_min_max(u0, u1);
    let arc = |z| Curve::from(Ellipse::new_circle(k, Point3::new(0., 0., z),
        Point3::new(1., 0., 0.), Point3::new(0., 1., 0.), span, 2., &EllipseOptions::default()).unwrap());
    let bottom = arc(z0);
    let top = arc(z1);
    let ends = |curve: &Curve, start: bool| {
        let range = curve.natural_interval();
        curve.evaluate_point(k, if start { range.min() } else { range.max() }).unwrap()
    };
    let right = Curve::from(Line::from_points(ends(&bottom, false), ends(&top, false), 3));
    let left = Curve::from(Line::from_points(ends(&top, true), ends(&bottom, true), 3));
    use OrientType::{Opposite, Same};
    if clockwise {
        (vec![Some(bottom), Some(left), Some(top), Some(right)], vec![Opposite, Opposite, Same, Opposite])
    } else {
        (vec![Some(bottom), Some(right), Some(top), Some(left)], vec![Same, Same, Opposite, Same])
    }
}
