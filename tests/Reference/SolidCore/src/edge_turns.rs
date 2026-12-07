use solidcore::{
    Brep, Kernel, Vec3,
    blend::fillet_executive::api::fillet_edges,
    blend::fillet_section::{
        definition_box::{definition_enclosable, definition_partials_over_box, gn_def_face_of},
        section::GnSectionFsg,
        station::{Nurbs, as_b_spline, span},
    },
    curve::curve::Curve,
    geom::{axis2_placement::Axis2Placement, extent1d::Extent1d},
    math::{Point2, Point3},
    nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    nurbs::{b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, p1::SurfParamType},
        b_spline_surface_n_lib::p2::OrientType, knots::Side, math::CPoint},
    primitive::{api_curves::{create_arc, create_line_segment}, api_primitives::{create_box, create_cylinder, create_cylindrical_box, create_torus}},
    query::{
        api_queries::{edge_closest_point, get_edges},
        edge::edge_faces,
        edge_turn::{convex_at, joint_turn, leaving, leaving_derivative, turn_at},
        tangent_edge::{G2, Tangency, g2_all_along, tangent_all_along},
    },
    sweep::api_brep::create_linear_sweep,
    surface::{
        procedural_blend::{BlendDefinitionInput, ProceduralBlend},
        surface::{Surface, SurfaceKind},
    },
    topology::{EdgeId, VertexId, brep::p5::create_wire_edge_from_curve, edge, face,
        edgeuse::{p1::{self as edge_use, UvTrimCurveArg, set_uv_trim_curve, uv_trim_curve}, p2::rebuild_uv_trim_curve}},
};

const SMOOTH: f64 = 0.5 * std::f64::consts::PI / 180.0;

fn main() {
    for (key, a, b) in [
        ("joint-straight", [1., 0.], [2., 0.]),
        ("joint-square", [1., 0.], [0., 3.]),
        ("joint-reverse", [1., 0.], [-1., 0.]),
        ("joint-shallow", [2., 0.], [3., 1e-10]),
        ("joint-zero", [0., 0.], [1., 0.]),
        ("joint-small", [1e-12, 0.], [1., 0.]),
        ("joint-nan", [f64::NAN, 0.], [1., 0.]),
    ] {
        let answer = joint_turn(a, b);
        let ops = solidcore_ops::joint_turn::joint_turn(a, b);
        assert_eq!(answer.as_ref().ok(), ops.as_ref().ok());
        scalar(key, answer.ok());
    }

    let mut k = Kernel::default();
    let mut box_body = create_box(&mut k, point(0., 0., 0.), 10., 6., 4.).unwrap();
    let a = pick(&k, &box_body, point(5., 0., 4.));
    let b = pick(&k, &box_body, point(0., 3., 4.));
    let corner = shared(&box_body, a, b);
    scalar("corner-square", turn_at(&k, &box_body, a, b, corner).unwrap());
    scalar("corner-reverse", turn_at(&k, &box_body, a, a, corner).unwrap());
    tangent("tangent-box", &k, &mut box_body, a, SMOOTH);
    tangent("tangent-box-wide", &k, &mut box_body, a, std::f64::consts::FRAC_PI_2 + 1e-10);

    let stadium = [
        line([0., 0.], [20., 0.]),
        Curve::from(create_arc(point(20., 5., 0.), 5., -90., 90.).unwrap()),
        line([20., 10.], [0., 10.]),
        Curve::from(create_arc(point(0., 5., 0.), 5., 90., 270.).unwrap()),
    ];
    let stadium = sweep(&mut k, &stadium, 4.);
    let straight = pick(&k, &stadium, point(10., 0., 4.));
    let arc = pick(&k, &stadium, point(25., 5., 4.));
    let wall = pick(&k, &stadium, point(20., 0., 2.));
    let corner = shared(&stadium, straight, arc);
    scalar("corner-tangent", turn_at(&k, &stadium, straight, arc, corner).unwrap());
    scalar("corner-wall", turn_at(&k, &stadium, straight, wall, corner).unwrap());

    let l = polygon(&[[0., 0.], [10., 0.], [10., 4.], [4., 4.], [4., 10.], [0., 10.]]);
    let mut l = sweep(&mut k, &l, 5.);
    for (key, position) in [("convex-inner", point(4., 4., 2.5)), ("convex-outer", point(10., 0., 2.5))] {
        let edge = pick(&k, &l, position);
        convexity(key, &k, &mut l, edge, SMOOTH);
    }
    let a = (0.3_f64).to_radians();
    let kink = polygon(&[[0., 0.], [10., 0.], [20., 10. * a.tan()], [20., 12.], [0., 12.]]);
    let mut kink = sweep(&mut k, &kink, 5.);
    let edge = pick(&k, &kink, point(10., 0., 2.5));
    convexity("convex-kink-below", &k, &mut kink, edge, (0.2_f64).to_radians());
    convexity("convex-kink-above", &k, &mut kink, edge, SMOOTH);
    convexity("convex-kink-near-below", &k, &mut kink, edge, a - 1e-10);
    convexity("convex-kink-near-above", &k, &mut kink, edge, a + 1e-10);
    tangent("tangent-kink-below", &k, &mut kink, edge, (0.2_f64).to_radians());
    tangent("tangent-kink-above", &k, &mut kink, edge, SMOOTH);
    tangent("tangent-kink-limit", &k, &mut kink, edge, a);

    let mut cylinder = create_cylinder(&mut k, point(0., 0., 0.), 3., 7.).unwrap();
    let rim = pick(&k, &cylinder, point(0., 3., 0.));
    let seam = pick(&k, &cylinder, point(3., 0., 3.5));
    let rim_vertex = ends(&cylinder, rim)[0];
    vector("direction-closed", leaving(&k, &cylinder, rim, rim_vertex).unwrap());
    convexity("convex-closed", &k, &mut cylinder, rim, SMOOTH);
    convexity("convex-smooth", &k, &mut cylinder, seam, SMOOTH);
    tangent("tangent-cylinder-seam", &k, &mut cylinder, seam, SMOOTH);
    tangent("tangent-cylinder-rim", &k, &mut cylinder, rim, SMOOTH);
    curvature("g2-cylinder", &k, &mut cylinder, seam, SMOOTH);
    chart_period_shift(&k, &mut cylinder, rim);

    let mut sector = create_cylindrical_box(&mut k, point(0., 0., 0.), 7., 1., 3., 12., 103.).unwrap();
    let m = 57.5_f64.to_radians();
    let rim = pick(&k, &sector, point(3. * m.cos(), 3. * m.sin(), 0.));
    for usage in edge::edgeuses(&sector, rim, None, None).unwrap() {
        if uv_trim_curve(&sector, usage).unwrap().0.is_none() {
            rebuild_uv_trim_curve(&k, &mut sector, usage).expect("Recover the sector's authored trim");
        }
    }
    convexity("convex-sector-rim", &k, &mut sector, rim, SMOOTH);
    tangent("tangent-sector-rim", &k, &mut sector, rim, SMOOTH);
    chart_clamp_cases(&mut k);
    g2_cases(&mut k);
    for mode in ["planar", "bump", "c0", "c1", "c2", "c0-pair", "c0-three-cells"] {
        procedural_partials(&k, mode);
    }
    procedural_rail_cases(&mut k);

    let kink_points = [Vec3::ZERO, Vec3::new(2., 0., 0.), Vec3::new(2., 3., 0.)];
    let stationary_points = [Vec3::ZERO, Vec3::ZERO, Vec3::new(2., 0., 0.)];
    for (key, points, degree, knots, multiplicities, interval, at_start) in [
        ("jet-knot-start", &kink_points, 1, &[0., 1., 2.][..], &[2, 1, 2][..], [1., 2.], true),
        ("jet-knot-end", &kink_points, 1, &[0., 1., 2.][..], &[2, 1, 2][..], [0., 1.], false),
        ("jet-stationary", &stationary_points, 2, &[0., 1.][..], &[3, 3][..], [0., 1.], true),
    ] {
        let curve = BSplineCurve::create_canonical(&CanonicalData {
            dim: 3, degree, control_points: points, form: BSplineCurveForm::Unspecified,
            knot_multiplicities: multiplicities, knots, knot_type: KnotType::Unspecified, weights: None, trim: None,
        }).unwrap();
        let mut wire = Brep::new_with_infinite_region().unwrap();
        let edge = create_wire_edge_from_curve(&mut k, &mut wire, Curve::from(curve),
            Extent1d::from_min_max(interval[0], interval[1])).unwrap();
        let vertex = ends(&wire, edge)[usize::from(!at_start)];
        vector(key, leaving_derivative(&k, &wire, edge, at_start).unwrap());
        vector(&format!("{key}-direction"), leaving(&k, &wire, edge, vertex).unwrap());
        convexity(&format!("{key}-convexity"), &k, &mut wire, edge, SMOOTH);
        if at_start {
            tangent(&format!("{key}-tangency"), &k, &mut wire, edge, SMOOTH);
        }
    }
}

// Replays the skew pipe-to-plate round in solidcore/tests/tangent_edge.rs
// and the terminal support continuation in definition_box.rs.
fn procedural_rail_cases(k: &mut Kernel) {
    use solidcore::boolean::api_brep::boolean_union;
    use solidcore_convert::brep::to_record;
    let plate = create_box(k, Point3::ZERO, 60., 40., 10.).unwrap();
    let mut pipe = create_cylinder(k, Point3::ZERO, 10., 60.).unwrap();
    let phi = 4_f64.to_radians();
    let placement = Axis2Placement::new(point(0., 20., 16.), Vec3::new(-phi.sin(), 0., -phi.cos()), Vec3::Y);
    solidcore::topology::brep::p5::transform(k, &mut pipe, &placement, None, false).unwrap();
    let mut body = boolean_union(k, plate, pipe).unwrap();
    let hint = point(30., 29.2, 10.);
    let root = get_edges(&body).unwrap().into_iter().filter_map(|e| {
        edge_closest_point(k, &body, e, hint).ok().map(|c| (c.closest.distance, e))
    }).filter(|(d, _)| *d < 1.).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1;
    fillet_edges(k, &mut body, &[root], 2., 1, 1, 1.).unwrap();
    let round = body.faces().ids().find(|&f| {
        face::p2::surface(&body, f).unwrap().is_some_and(definition_enclosable)
    }).unwrap();
    let definition = face::p2::surface(&body, round).unwrap().unwrap().clone();
    let net = Nurbs::of(&as_b_spline(k, &definition).unwrap().unwrap()).unwrap();
    let u1 = net.u[net.nu];
    let v0 = net.v[net.q];
    let v1 = net.v[net.nv];
    let u0 = u1 - 0.002;
    let ku = span(&net.u, net.p, net.nu, 0.5 * (u0 + u1));
    for (key, v) in [("procedural-end-first", v0), ("procedural-end-second", v1)] {
        let kv = span(&net.v, net.q, net.nv, v);
        let mut prepared = gn_def_face_of(k, &definition).unwrap();
        let mut normal_len = |a, b| {
            let p = definition_partials_over_box(k, &mut prepared, &net, ku, kv, a, b, v, v, 1).unwrap();
            let (su, sv) = (p.at(1, 0), p.at(0, 1));
            let n = [su.y * sv.z - su.z * sv.y, su.z * sv.x - su.x * sv.z, su.x * sv.y - su.y * sv.x];
            (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt()
        };
        let length = normal_len(u0, u1);
        assert!(length.lo > 0. && length.hi.is_finite());
        print!("{key}\t{u0:.17e}\t{u1:.17e}\t{v:.17e}\t{:.17e}\t{:.17e}", length.lo, length.hi);
        for u in [u0, 0.5 * (u0 + u1), u1] {
            let at = normal_len(u, u);
            assert!(at.lo >= length.lo && at.hi <= length.hi);
            print!("\t{:.17e}", 0.5 * (at.lo + at.hi));
        }
        println!();
    }

    let (record, order) = to_record(k, &mut body).unwrap();
    let edges = order.record_edges();
    let mut rails = face::p4::edges(&body, round, None, false, None).unwrap();
    rails.retain(|&e| {
        let t = edge::interval(&body, e).unwrap();
        let curve = edge::curve(&body, e).unwrap().unwrap();
        let x = |s| curve.evaluate_point(k, s).unwrap().x;
        (x(t.max()) - x(t.min())).abs() > 1.
    });
    rails.sort_by_key(|edge| edges[edge]);
    rails.dedup();
    assert_eq!(rails.len(), 2);
    println!("procedural-skew\t{}", serde_json::to_string(&record).unwrap());
    println!("procedural-skew-ids\t{}\t{}\t{}", order.record_faces()[&round], edges[&rails[0]], edges[&rails[1]]);
    for (key, rail) in [("procedural-skew-g1-first", rails[0]), ("procedural-skew-g1-second", rails[1])] {
        tangent(key, k, &mut body, rail, SMOOTH);
    }
    for (key, rail) in [("procedural-skew-g2-first", rails[0]), ("procedural-skew-g2-second", rails[1])] {
        curvature(key, k, &mut body, rail, SMOOTH);
    }
    for (name, &rail) in ["first", "second"].iter().zip(&rails) {
        procedural_edge_frames(k, &mut body, round, rail, name);
    }
}

fn procedural_edge_frames(k: &Kernel, body: &mut Brep, face: solidcore::FaceId, rail: EdgeId, name: &str) {
    use solidcore::{
        query::edge::radial_sector_classify,
        surface::procedural_blend::NetScope,
        topology::edgeuse::{
            p2::{BinormalEval, evaluate_binormal_step_off_into},
            p3::{BinormalOptions, calc_sector_angle, evaluate_binormal_uv},
        },
    };
    let _exact = NetScope::exact(k);
    let use_ = edge::edgeuses(body, rail, None, None).unwrap().into_iter().find(|&usage| {
        edge_use::face(body, usage).unwrap() == Some(face) &&
            edge_use::faceuse_orientation(body, edge_use::faceuse(body, usage).unwrap().unwrap()).unwrap() == OrientType::Same
    }).unwrap();
    let mate = edge_use::mate(body, use_).unwrap().unwrap();
    let parameter = edge::interval(body, rail).unwrap().mid();
    for (side, usage) in [("forward", use_), ("reverse", mate)] {
        let evaluation = evaluate_binormal_uv(k, body, usage, parameter, false, &BinormalOptions { want_uv_vector: true }).unwrap();
        let direction = evaluation.uv_vector.unwrap();
        emit(&format!("procedural-frame-{name}-{side}"), evaluation.eval, &[direction.x, direction.y]);

        let mut step = evaluation.eval;
        evaluate_binormal_step_off_into(k, body, usage, parameter, 0.02, &Default::default(), &mut step).unwrap();
        emit(&format!("procedural-step-{name}-{side}"), step, &[]);
    }
    let radial = edge_use::radial(body, use_).unwrap().unwrap();
    let angle = calc_sector_angle(k, body, use_, parameter).unwrap();
    let sector = radial_sector_classify(k, body, rail, 0.5, use_, use_).unwrap().code();
    let radial_class = radial_sector_classify(k, body, rail, 0.5, use_, radial).unwrap().code();
    println!("procedural-sector-{name}\t{angle:.17e}\t{sector}\t{radial_class}");

    fn emit(key: &str, e: BinormalEval, extra: &[f64]) {
        let speed = (e.tangent.x * e.tangent.x + e.tangent.y * e.tangent.y + e.tangent.z * e.tangent.z).sqrt();
        let tangent = e.tangent / speed;
        let scale = if extra.is_empty() { speed } else { 1. };
        let b = e.binormal / scale;
        print!("{key}");
        for value in [e.point.x, e.point.y, e.point.z, tangent.x, tangent.y, tangent.z, e.face_normal.x, e.face_normal.y,
            e.face_normal.z, b.x, b.y, b.z, e.uv.x, e.uv.y].iter().chain(extra) {
            print!("\t{value:.17e}");
        }
        println!();
    }
}

// Uses the radius-two supports in solidcore/tests/wr698_procedural_blend_definition.rs.
fn procedural_partials(k: &Kernel, mode: &str) {
    let bilinear = |points: [Point3; 4]| {
        BSplineSurface::create_bilinear_surface(points[0], points[1], points[2], points[3]).unwrap()
    };
    let o = Point3::ZERO;
    let crossing = mode.starts_with('c');
    let knot_support = |for_first: bool| {
        let (degree, knots, repeats): (usize, &[f64], &[usize]) = match mode {
            "c1" => (2, &[0., 0., 0., 0.5, 1., 1., 1.], &[3, 1, 3]),
            "c2" => (3, &[0., 0., 0., 0., 0.5, 1., 1., 1., 1.], &[4, 1, 4]),
            "c0-three-cells" => (2, &[0., 0., 0., 0.499995, 0.499995, 0.500005, 0.500005, 1., 1., 1.], &[3, 2, 2, 3]),
            _ => (2, &[0., 0., 0., 0.5, 0.5, 1., 1., 1.], &[3, 2, 3]),
        };
        let count = knots.len() - degree - 1;
        let points: Vec<_> = (0..count).flat_map(|i| {
            let x = knots[i + 1..=i + degree].iter().sum::<f64>() * 10. / degree as f64;
            let h = if i == count - 1 { 0.025 } else { 0. };
            [0., 10.].map(|v| if for_first { point(x, h, v) } else { point(x, v, h) })
        }).collect();
        let mut unique = knots.to_vec();
        unique.dedup();
        Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: degree, v_degree: 1, control_points: &points, form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: repeats, v_multiplicities: &[2, 2],
            u_knots: &unique, v_knots: &[0., 1.], knot_type: KnotType::Unspecified,
            weights: None, uv_domain: None,
        }).unwrap())
    };
    let first = if crossing {
        knot_support(true)
    } else {
        Surface::from(bilinear([o, point(10., 0., 0.), point(0., 0., 10.), point(10., 0., 10.)]))
    };
    let second = if mode == "bump" {
        let points: Vec<_> = (0..3).flat_map(|i| (0..3).map(move |j| {
            point(5. * f64::from(i), 5. * f64::from(j), if i == 1 && j == 1 { 0.6 } else { 0. })
        })).collect();
        Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 2, v_degree: 2, control_points: &points, form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[3, 3], v_multiplicities: &[3, 3], u_knots: &[0., 1.], v_knots: &[0., 1.],
            knot_type: KnotType::Unspecified, weights: None, uv_domain: None,
        }).unwrap())
    } else if mode == "c0-pair" {
        knot_support(false)
    } else {
        Surface::from(bilinear([o, point(10., 0., 0.), point(0., 10., 0.), point(10., 10., 0.)]))
    };
    let form = bilinear([o, point(1., 0., 0.), point(0., 1., 0.), point(1., 1., 0.)]);
    let leader = BSplineCurve::create_line_segment(3, point(0., 2., 2.), point(10., 2., 2.)).unwrap();
    let seed = BSplineCurve::create_line_segment(3, point(0., 0.2, 0.), point(1., 0.2, 0.)).unwrap();
    let blend = ProceduralBlend::create(k, &form, &BlendDefinitionInput {
        supports: [&first, &second], sides: [-1., 1.], offsets: [2., 2.], law: None,
        order: 1, thumbweight: 0., leader: &leader, seeds: [&seed, &seed], bound: 1e-3, chamfer: None,
    }, |n, w| GnSectionFsg::is_valid(n as usize, w)).unwrap();
    let center = if crossing { 0.5 } else { 0.37 };
    let order = if crossing && mode != "c2" { 1 } else { 2 };
    let lower = center - 0.00001;
    let upper = center + 0.00001;
    let surface = Surface::from(blend.clone());
    let net = Nurbs::of(&form).unwrap();
    let mut definition = gn_def_face_of(k, &surface).unwrap();
    let bounds = definition_partials_over_box(k, &mut definition, &net, 1, 1, lower, upper, 0.59999, 0.60001, order);
    if mode == "c0-three-cells" {
        assert!(bounds.is_err());
        println!("definition-c0-three-cells\t0");
        return;
    }
    let bounds = bounds.unwrap_or_else(|error| panic!("definition-{mode}: {error}"));
    print!("definition-{mode}");
    for (s, t) in [(lower, 0.6), (center, 0.60001), (upper, 0.59999)] {
        let jets = blend.evaluate_definition(k, s, t, 2, 2).unwrap();
        for (i, j) in [(1, 0), (0, 1), (2, 0), (1, 1), (0, 2)] {
            if i + j > order {
                continue;
            }
            let value = jets[i][j];
            let interval = bounds.at(i, j);
            for (x, certified) in [(value.x, interval.x), (value.y, interval.y), (value.z, interval.z)] {
                assert!(certified.lo - 1e-11 <= x && x <= certified.hi + 1e-11, "{i},{j}: {x}, {certified:?}");
                print!("\t{x:.17e}");
            }
        }
    }
    println!();
}

// Replays the closed forms in solidcore/tests/g2_all_along.rs.
fn g2_cases(k: &mut Kernel) {
    let mut torus = create_torus(k, point(0., 0., 0.), 10., 3.).unwrap();
    let edges = get_edges(&torus).unwrap();
    assert!(!edges.is_empty());
    for edge in edges {
        assert_eq!(g2_all_along(k, &mut torus, edge, SMOOTH, SMOOTH).unwrap(), Some(G2::Continuous));
    }
    println!("g2-torus\t1");

    let mut body = create_box(k, point(0., 0., 0.), 10., 6., 4.).unwrap();
    let edge = pick(k, &body, point(5., 0., 4.));
    curvature("g2-box", k, &mut body, edge, SMOOTH);
    fillet_edges(k, &mut body, &[edge], 1., 1, 2, 0.).unwrap();
    let top = pick(k, &body, point(5., 1., 4.));
    let front = pick(k, &body, point(5., 0., 3.));
    curvature("g2-round-top", k, &mut body, top, SMOOTH);
    curvature("g2-round-front", k, &mut body, front, SMOOTH);
    curvature("g2-round-loose", k, &mut body, top, 2.);

    let mut body = create_box(k, point(0., 0., 0.), 10., 10., 10.).unwrap();
    let edge = pick(k, &body, point(5., 0., 10.));
    fillet_edges(k, &mut body, &[edge], 2., 1, 2, 0.).unwrap();
    let rail = pick(k, &body, point(5., 0., 8.));
    tangent("definition-round-g1", k, &mut body, rail, SMOOTH);
    curvature("definition-round-g2", k, &mut body, rail, SMOOTH);
}

fn curvature(key: &str, k: &Kernel, body: &mut Brep, edge: EdgeId, limit: f64) {
    let (status, absolute, error) = match g2_all_along(k, body, edge, SMOOTH, limit).unwrap() {
        None => (0, 0., 0.),
        Some(G2::Continuous) => (1, 0., 0.),
        Some(G2::NotTangent) => (2, 0., 0.),
        Some(G2::Jumps { at, jump, within }) => {
            let span = solidcore::topology::edge::interval(body, edge).unwrap();
            assert!(span.min() <= at && at <= span.max());
            (3, jump.abs(), within)
        }
        Some(G2::Undecided { .. }) => (4, 0., 0.),
    };
    println!("{key}\t{status}\t{absolute:.17e}\t{error:.17e}");
}

// From solidcore/tests/tangent_edge.rs::a_pcurve_1e_15_off_a_knot_line_is_on_its_own_side.
fn chart_clamp_cases(k: &mut Kernel) {
    for (key, u, flat) in [
        ("chart-before-knot", 0.5 - 1e-15, false),
        ("chart-after-knot", 0.5 + 1e-15, false),
        ("chart-clamp-small", 1.0 + 1e-12, false),
        ("chart-clamp-large", 1.5, false),
        ("chart-convex-small", 1.0 + 1e-12, true),
        ("chart-convex-large", 1.5, true),
    ] {
        let angle = 10.0_f64.to_radians();
        let rise = 10. * angle.tan();
        let curves = polygon(&[[0., 0.], [10., 0.], [20., rise], [20., 12.], [0., 12.]]);
        let mut body = sweep(k, &curves, 5.);
        let ridge = pick(k, &body, point(10., 0., 2.5));
        let bottom = pick(k, &body, point(5., 0., 0.));
        let bottom_faces = edge_faces(&body, bottom).unwrap();
        let face_id = edge_faces(&body, ridge).unwrap().into_iter().find(|f| bottom_faces.contains(f)).unwrap();
        let occurrence = edge::edgeuses(&body, ridge, None, None).unwrap().into_iter()
            .find(|&usage| edge_use::face(&body, usage).unwrap() == Some(face_id)).unwrap();
        let n = face::p2::surface(&body, face_id).unwrap().unwrap()
            .evaluate_normal(k, Point2::new(0., 0.), Side::Left, Side::Left).unwrap();
        let (z0, z1) = if n.y < 0. { (0., 5.) } else { (5., 0.) };
        let row = |x, y| vec![CPoint::new(x, y, z0, 1.), CPoint::new(x, y, z1, 1.)];
        let net = [row(0., 0.), row(10., 0.), row(20., if flat { 0. } else { rise })];
        let surface = BSplineSurface::from_data(2, 1, 1, 1, 4, 3, &net, &[0., 0., 0.5, 1., 1.], &[0., 0., 1., 1.]).unwrap();
        body.face_mut(face_id).unwrap().surface = Some(Surface::from(surface));
        let interval = edge::interval(&body, ridge).unwrap();
        let cpw = [CPoint::new(u, 0., 0., 1.), CPoint::new(u, 1., 0., 1.)];
        let knots = [interval.min(), interval.min(), interval.max(), interval.max()];
        let trim = BSplineCurve::from_data(3, 1, 3, 1, &cpw, &knots).unwrap();
        set_uv_trim_curve(&mut body, occurrence, UvTrimCurveArg::New(Box::new(Curve::from(trim))), 0., true, None).unwrap();

        let decision = if flat {
            let vertex = ends(&body, ridge)[0];
            match convex_at(k, &mut body, ridge, vertex, SMOOTH) {
                Ok(Some(true)) => 1,
                Ok(Some(false)) => 2,
                Ok(None) => 3,
                Err(error) if error.to_string().contains("leaving its face's net") => 4,
                Err(error) => panic!("{key}: {error}"),
            }
        } else {
            match tangent_all_along(k, &mut body, ridge, SMOOTH) {
                Ok(Some(Tangency::Tangent)) => 1,
                Ok(Some(Tangency::NotTangent)) => 2,
                Ok(Some(Tangency::Undecided { .. })) => 3,
                Err(error) if error.to_string().contains("leaving its face's net") => 4,
                other => panic!("{key}: {other:?}"),
            }
        };
        println!("{key}\t{decision}");
    }
}

fn chart_period_shift(k: &Kernel, body: &mut Brep, rim: EdgeId) {
    let (occurrence, face) = edge::edgeuses(body, rim, None, None).unwrap().into_iter().find_map(|usage| {
        let face = edge_use::face(body, usage).ok().flatten()?;
        let surface = face::p2::surface(body, face).ok().flatten()?;
        (!matches!(surface.kind(), SurfaceKind::Plane(_))).then_some((usage, surface))
    }).unwrap();
    let domain = face.natural_uv_domain_with_nurb(k).unwrap();
    let offset = if face.is_periodic(k, &domain, SurfParamType::U).unwrap() {
        point(domain.x_length(), 0., 0.)
    } else {
        assert!(face.is_periodic(k, &domain, SurfParamType::V).unwrap());
        point(0., domain.y_length(), 0.)
    };
    let mut trim = uv_trim_curve(body, occurrence).unwrap().0.unwrap().clone();
    trim.transform(k, &Axis2Placement::new(offset, Vec3::X, Vec3::Y), None).unwrap();
    set_uv_trim_curve(body, occurrence, UvTrimCurveArg::New(Box::new(trim)), 0., true, None).unwrap();
    let error = tangent_all_along(k, body, rim, SMOOTH).unwrap_err();
    assert!(error.to_string().contains("leaving its face's net"), "{error}");
    println!("chart-period-shift\t4");
}

fn point(x: f64, y: f64, z: f64) -> Point3 { Point3::new(x, y, z) }

fn line(a: [f64; 2], b: [f64; 2]) -> Curve {
    Curve::from(create_line_segment(point(a[0], a[1], 0.), point(b[0], b[1], 0.)).unwrap())
}

fn polygon(points: &[[f64; 2]]) -> Vec<Curve> {
    points.iter().zip(points.iter().cycle().skip(1)).map(|(a, b)| line(*a, *b)).collect()
}

fn sweep(k: &mut Kernel, curves: &[Curve], height: f64) -> Brep {
    let refs: Vec<_> = curves.iter().map(Some).collect();
    create_linear_sweep(k, &refs, Vec3::new(0., 0., 1.), height, true).unwrap()
}

fn pick(k: &Kernel, b: &Brep, p: Point3) -> EdgeId {
    get_edges(b).unwrap().into_iter().filter_map(|e| {
        edge_closest_point(k, b, e, p).ok().map(|c| (c.closest.distance, e))
    }).filter(|(d, _)| *d < 1e-6).min_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1
}

fn ends(b: &Brep, e: EdgeId) -> [VertexId; 2] {
    [edge::start_vertex(b, e).unwrap().unwrap(), edge::end_vertex(b, e).unwrap().unwrap()]
}

fn shared(body: &Brep, a: EdgeId, b: EdgeId) -> VertexId {
    ends(body, a).into_iter().find(|v| ends(body, b).contains(v)).unwrap()
}

fn convexity(key: &str, k: &Kernel, b: &mut Brep, e: EdgeId, smooth: f64) {
    print!("{key}");
    for v in ends(b, e) {
        let value = match convex_at(k, b, e, v, smooth).unwrap_or_else(|error| panic!("{key}: {error}")) {
            None => 0, Some(false) => -1, Some(true) => 1,
        };
        print!("\t{value}");
    }
    println!();
}

fn scalar(key: &str, value: Option<f64>) {
    println!("{key}\t{}\t{:.17e}", u8::from(value.is_some()), value.unwrap_or(0.));
}

fn tangent(key: &str, k: &Kernel, body: &mut Brep, e: EdgeId, limit: f64) {
    let decide = tangent_all_along(k, body, e, limit).unwrap_or_else(|error| panic!("{key}: {error}"));
    let status = match decide {
        Some(Tangency::Tangent) => 1,
        Some(Tangency::NotTangent) => 2,
        Some(Tangency::Undecided { at, .. }) => {
            let span = edge::interval(body, e).unwrap();
            assert!(span.min() < at && at < span.max());
            3
        }
        None => 0,
    };
    println!("{key}\t{status}");
}

fn vector(key: &str, value: Option<Vec3>) {
    let v = value.unwrap_or(Vec3::ZERO);
    println!("{key}\t{}\t{:.17e}\t{:.17e}\t{:.17e}", u8::from(value.is_some()), v.x, v.y, v.z);
}
