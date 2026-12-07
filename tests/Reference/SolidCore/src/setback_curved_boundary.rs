// Replays curved corners from issue_2343_curved_setback.rs.
use crate::setback_clearance::{d_prism, d_prism_at};
use crate::setback_corner::emit_net;
use solidcore::{
    Brep, Kernel, SolidError,
    blend::{
        blend_refusal::{BlendRefusal, SetbackTooLongWhy, SetbackTooShortWhy},
        blend_setback::{Face, FaceKind, Round, fill_hole},
        fillet_executive::session::FilletSession,
        fillet_solver::p1::FilletSurfaceGeneratorType,
    },
    boolean::api_brep::{boolean_difference, boolean_union},
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_volume_default, face_area},
    math::{Point3, Vec3},
    nurbs::{
        b_spline_curve::KnotType,
        b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType},
    },
    primitive::api_primitives::{create_box, create_cone, create_cylinder, create_sphere},
    query::api_queries::edge_closest_point,
    surface::{
        procedural_blend::{BlendRef, convert::corner_to_record,
            record::{CornerRecord, NurbsSurfaceRecord, QuadricKindRecord, SupportRecord}},
        surface::Surface,
    },
    topology::{EdgeId, edge, edgeuse::p1 as edgeuse, face, brep::{
        p5::{StitchAndOrientOptions, remove_faces, stitch_and_orient},
        validation::{CheckLevel, check_brep},
    }},
};
use solidcore_convert::brep::to_record;
use std::error::Error;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|err| err.to_string()))?
        .join().map_err(|_| "curved setback probe panicked")??;
    Ok(())
}

pub(super) fn run_rail_limits() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let corner = Point3::new(8., 6., 20.);
    let picks = [Point3::new(8., 0., 20.), Point3::new(8., 6., 5.), Point3::new(-10., 0., 20.)];
    let radii = [1., 1.5, 2.];
    let mut shallow = d_prism(&mut k, 8., 20.)?;
    let edges = pick_edges(&k, &shallow, picks)?;
    let edge_tolerance = edge::tolerance(&shallow, edges[0])?;
    emit_limit_source(&mut k, &mut shallow, "shallow-raw", "source-edge-tolerances")?;
    for (name, asked, why) in [
        ("past-rails", 10.5, SetbackTooLongWhy::PastRails),
        ("past-guide", 13., SetbackTooLongWhy::Overlap),
    ] {
        let mut source = d_prism(&mut k, 8., 20.)?;
        let guides = pick_edges(&k, &source, picks)?;
        let (largest, _) = read_setback_limit(&mut k, &mut source, &guides, &radii, corner, asked, why)?;
        println!("{name}\t{asked:.17e}\t{largest:.17e}\t{edge_tolerance:.17e}");
    }
    Ok(())
}

pub(super) fn run_face_limits() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let corner = Point3::new(8., 6., 20.);
    let picks = [Point3::new(8., 0., 20.), Point3::new(8., 6., 5.), Point3::new(-10., 0., 20.)];
    let radii = [1., 1.5, 2.];
    for (name, x, y, radius, asked, why) in [
        ("spring-leaves", 0., 0., 6.9, 8.5, SetbackTooLongWhy::SpringLeaves),
        ("piece-holds-edge", 6.7, 3., 0.15, 7.5, SetbackTooLongWhy::PieceHoldsEdge),
    ] {
        let prism = d_prism(&mut k, 8., 20.)?;
        let tool = create_cylinder(&mut k, Point3::new(x, y, -1.), radius, 22.)?;
        let mut source = boolean_difference(&mut k, prism, tool)?;
        emit_limit_source(&mut k, &mut source, &format!("{name}-raw"), &format!("{name}-edge-tolerances"))?;
        let guides = pick_edges(&k, &source, picks)?;
        let (largest, tolerance) = read_setback_limit(&mut k, &mut source, &guides, &radii, corner, asked, why)?;
        println!("{name}\t{asked:.17e}\t{largest:.17e}\t{tolerance:.17e}\t{x:.17e}\t{y:.17e}\t{radius:.17e}");
    }
    Ok(())
}

pub(super) fn run_short_limits() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe_short_limits().map_err(|err| err.to_string()))?
        .join().map_err(|_| "short setback probe panicked")??;
    Ok(())
}

pub(super) fn run_conical(only_shells: bool) -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(move || observe_conical(only_shells).map_err(|err| err.to_string()))?
        .join().map_err(|_| "conical setback probe panicked")??;
    Ok(())
}

fn observe_conical(only_shells: bool) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let slope = (std::f64::consts::PI / 6.0).tan();
    let radius = 10. - 6. * slope;
    let frustum = create_cone(&mut k, Point3::ZERO, 10., radius, 6.)?;
    let cutter = create_box(&mut k, Point3::new(-20., -20., -1.), 20., 40., 10.)?;
    let mut body = boolean_difference(&mut k, frustum, cutter)?;
    if !only_shells {
        emit_limit_source(&mut k, &mut body, "cone-frustum-raw", "cone-frustum-edge-tolerances")?;
    }
    let mut guides = pick_edges(&k, &body, [
        Point3::new(0., 0., 6.), Point3::new(0., 10. - 3. * slope, 3.)
    ])?;
    let mut radii = vec![1.25, 1.5];
    let arcs = edges_on(&k, &body, |point|
        (point.z - 6.).abs() <= 1e-7 && (point.x.hypot(point.y) - radius).abs() <= 1e-7)?;
    radii.extend(std::iter::repeat_n(2., arcs.len()));
    guides.extend(arcs);
    // The accepted grown station from cone_frustum_named_and_twice_asked_setbacks_build.
    let setback = 1.102 * 1.715_475_624_592_318_2;
    let name = if only_shells { "cone-frustum-insertion" } else { "cone-frustum" };
    observe_case(&mut k, name, body, &guides, &radii, Some((Point3::new(0., radius, 6.), setback)))
}

fn observe_short_limits() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let y = 84_f64.sqrt();
    let corner = Point3::new(4., y, 10.);
    let picks = [Point3::new(4., 0., 10.), Point3::new(4., y, 5.), Point3::new(-10., 0., 10.)];
    let mut raw = d_prism(&mut k, 4., 10.)?;
    emit_limit_source(&mut k, &mut raw, "prism-raw", "source-edge-tolerances")?;
    for (name, asked, expected) in [
        ("rails-cross", 2.8, SetbackTooShortWhy::RailsCross),
        ("concave-fill", 3.05, SetbackTooShortWhy::ConcaveFill),
    ] {
        let mut source = d_prism(&mut k, 4., 10.)?;
        let guides = pick_edges(&k, &source, picks)?;
        let vertex = vertex_at(&source, corner)?;
        let mut session = FilletSession::new(&mut k, &mut source)?;
        session.prepare_per_edge_constant_radius(&mut k, &guides, &[2., 2.5, 3.],
            &[FilletSurfaceGeneratorType::Circular; 3], 1, 1.)?;
        session.set_set_back_fill(vertex, asked, 0., false);
        session.create_corners(&mut k, None)?;
        let at = session.fillet_corners()?.into_iter().find(|&id| session.corner(id).is_ok_and(|c| c.vertex == Some(vertex)))
            .ok_or("missing corner for short setback limit")?;
        match session.do_filleting(&mut k, None) {
            Err(SolidError::BlendRefused {
                refusal: BlendRefusal::SetbackTooShort { vertex: declined, least, why },
                ..
            }) if declined == vertex && why == expected => {
                let tolerance = session.corner(at)?.approx_tol_3d;
                println!("{name}\t{asked:.17e}\t{least:.17e}\t{tolerance:.17e}");
            }
            result => return Err(format!("expected {name} setback refusal: {result:?}").into()),
        }
    }
    Ok(())
}

fn emit_limit_source(k: &mut Kernel, source: &mut Brep, raw_key: &str, tolerance_key: &str) -> Result<(), Box<dyn Error>> {
    let (raw, order) = to_record(k, source).map_err(|err| format!("setback limit source record: {err:?}"))?;
    println!("{raw_key}\t{}", serde_json::to_string(&raw)?);
    // The exporter combines edge, face and body tolerances. Setback uses the
    // individual edge tolerance on the original kernel entity.
    print!("{tolerance_key}");
    for id in order.edges {
        print!("\t{:.17e}", edge::tolerance(source, id)?);
    }
    println!();
    Ok(())
}

fn observe() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let flat = 4.;
    let height = 10.;
    let y = (100_f64 - flat * flat).sqrt();
    let prism = d_prism(&mut k, flat, height)?;
    let edges = pick_edges(&k, &prism,
        [Point3::new(flat, 0., height), Point3::new(flat, y, 5.), Point3::new(-10., 0., height)])?;
    observe_case(&mut k, "d-prism", prism, &edges, &[2., 2.5, 3.], None)?;
    let tip = 62.0 + 1.0 / 6.0;
    let x = tip - 21.;
    let disc = create_cylinder(&mut k, Point3::new(tip, -21., 0.), 21., 10.)?;
    let plate = create_box(&mut k, Point3::new(0., -21., 0.), x, 21., 10.)?;
    let corner = create_box(&mut k, Point3::new(x, -21., 0.), 21., 21., 10.)?;
    let curved = boolean_difference(&mut k, corner, disc)?;
    let knife_edge = boolean_union(&mut k, plate, curved)?;
    let edges = pick_edges(&k, &knife_edge,
        [Point3::new(20., -21., 10.), Point3::new(47.3174, -6.1508, 10.), Point3::new(x, -21., 5.)])?;
    observe_case(&mut k, "knife-edge", knife_edge, &edges, &[2., 2.5, 3.], None)?;

    let block = create_box(&mut k, Point3::ZERO, 40., 40., 20.)?;
    let tool = d_prism_at(&mut k, Point3::new(20., 20., 10.), 8., 4., 11.)?;
    let mut pocket = boolean_difference(&mut k, block, tool)?;
    let (raw, _) = to_record(&mut k, &mut pocket).map_err(|err| format!("d-pocket source record: {err:?}"))?;
    println!("d-pocket-raw\t{}", serde_json::to_string(&raw)?);
    let edges = pick_edges(&k, &pocket, [
        Point3::new(24., 20., 10.),
        Point3::new(24., 20. + 48_f64.sqrt(), 15.),
        Point3::new(12., 20., 10.),
    ])?;
    observe_case(&mut k, "d-pocket", pocket, &edges, &[2., 2.5, 3.], None)?;

    let prism = d_prism(&mut k, 4., 10.)?;
    let edges = pick_edges(&k, &prism, [Point3::new(4., 0., 10.), Point3::new(4., y, 5.), Point3::new(-10., 0., 10.)])?;
    observe_case(&mut k, "d-prism-named", prism, &edges, &[2., 2.5, 3.],
        Some((Point3::new(4., y, 10.), 3.05 * 1.06)))?;

    let corner = Point3::new(8., 6., 20.);
    let picks = [Point3::new(8., 0., 20.), Point3::new(8., 6., 5.), Point3::new(-10., 0., 20.)];
    let radii = [1., 1.5, 2.];
    let mut shallow = d_prism(&mut k, 8., 20.)?;
    let edges = pick_edges(&k, &shallow, picks)?;
    let (largest, _) = read_setback_limit(&mut k, &mut shallow, &edges, &radii, corner, 10.5, SetbackTooLongWhy::PastRails)?;
    println!("shallow-d-prism-rail-limit\t10.5\t{largest:.17e}");
    let shallow = d_prism(&mut k, 8., 20.)?;
    let edges = pick_edges(&k, &shallow, picks)?;
    observe_case(&mut k, "shallow-d-prism", shallow, &edges, &radii, Some((corner, largest)))?;

    let prism = d_prism(&mut k, 8., 20.)?;
    let tool = create_cylinder(&mut k, Point3::new(0., 0., -1.), 6.9, 22.)?;
    let mut bored = boolean_difference(&mut k, prism, tool)?;
    let (raw, _) = to_record(&mut k, &mut bored).map_err(|err| format!("bored D-prism source record: {err:?}"))?;
    println!("bored-d-prism-raw\t{}", serde_json::to_string(&raw)?);
    let edges = pick_edges(&k, &bored, picks)?;
    observe_case(&mut k, "bored-d-prism", bored, &edges, &radii, Some((corner, 7.5)))?;

    let (sphere, edges, radii) = sphere_corner(&mut k)?;
    observe_case(&mut k, "sphere", sphere, &edges, &radii, None)?;

    let tool = create_cone(&mut k, Point3::new(4., 0., 14.), 2., 9., 7.)?;
    let block = create_box(&mut k, Point3::new(-20., -20., 0.), 24., 40., 20.)?;
    let cone = boolean_difference(&mut k, block, tool)?;
    let mut edges = pick_edges(&k, &cone, [Point3::new(4., 14., 20.), Point3::new(4., 5., 17.)])?;
    let mut radii = vec![1.25, 1.];
    let rim = edges_on(&k, &cone, |p| (p.z - 20.).abs() <= 1e-7 && ((p.x - 4.).hypot(p.y) - 8.).abs() <= 1e-7)?;
    radii.extend(std::iter::repeat_n(1.5, rim.len()));
    edges.extend(rim);
    observe_case(&mut k, "countersink", cone, &edges, &radii, Some((Point3::new(4., 8., 20.), 3.2)))
}

fn sphere_corner(k: &mut Kernel) -> Result<(Brep, Vec<EdgeId>, Vec<f64>), Box<dyn Error>> {
    let ball = create_sphere(k, Point3::ZERO, 10.)?;
    let cut_x = create_box(k, Point3::new(4., -20., -20.), 30., 40., 40.)?;
    let cut_y = create_box(k, Point3::new(-20., 4., -20.), 40., 30., 40.)?;
    let cut_z = create_box(k, Point3::new(-20., -20., -30.), 40., 40., 30.)?;
    let part = boolean_difference(k, ball, cut_x)?;
    let part = boolean_difference(k, part, cut_y)?;
    let sphere = boolean_difference(k, part, cut_z)?;
    let mut edges = pick_edges(k, &sphere, [Point3::new(4., 4., 4.)])?;
    let mut radii = vec![1.5];
    for (axis, radius) in [(0, 2.), (1, 2.5)] {
        let selected = edges_on(k, &sphere, |p|
            (p.component(axis) - 4.).abs() <= 1e-7 && (p.length() - 10.).abs() <= 1e-7)?;
        radii.extend(std::iter::repeat_n(radius, selected.len()));
        edges.extend(selected);
    }
    Ok((sphere, edges, radii))
}

pub(super) fn run_spherical() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| {
            fn capture() -> Result<(), Box<dyn Error>> {
                let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
                let (mut sphere, edges, radii) = sphere_corner(&mut k)?;
                emit_limit_source(&mut k, &mut sphere, "sphere-raw", "sphere-edge-tolerances")?;
                observe_case(&mut k, "sphere-insertion", sphere, &edges, &radii, None)
            }
            capture().map_err(|err| err.to_string())
        })?
        .join().map_err(|_| "spherical setback probe panicked")??;
    Ok(())
}

fn pick_edges<const N: usize>(k: &Kernel, body: &Brep, picks: [Point3; N]) -> Result<Vec<EdgeId>, Box<dyn Error>> {
    Ok(picks.into_iter().map(|p| {
        body.edge_list().iter().copied().filter_map(|edge| edge_closest_point(k, body, edge, p).ok()
            .map(|s| (s.closest.distance, edge))).min_by(|a, b| a.0.total_cmp(&b.0))
            .filter(|(distance, _)| *distance < 0.1).map(|(_, edge)| edge).ok_or("missing selected edge")
    }).collect::<Result<_, _>>()?)
}

fn edges_on(k: &Kernel, body: &Brep, on: impl Fn(Point3) -> bool) -> Result<Vec<EdgeId>, Box<dyn Error>> {
    let mut result = Vec::new();
    for &id in body.edge_list() {
        let Some(curve) = edge::curve(body, id)? else { continue; };
        let interval = edge::interval(body, id)?;
        let mut matches = true;
        for i in 0..=10 {
            if !on(curve.evaluate_point(k, interval.evaluate(f64::from(i) / 10.))?) {
                matches = false;
                break;
            }
        }
        if matches {
            result.push(id);
        }
    }
    Ok(result)
}

fn observe_case(k: &mut Kernel, name: &str, mut body: Brep, edges: &[EdgeId], radii: &[f64],
    asked: Option<(Point3, f64)>) -> Result<(), Box<dyn Error>> {
    let emit_shell = matches!(name, "d-prism" | "knife-edge" | "d-pocket" |
        "d-prism-named" | "shallow-d-prism" | "bored-d-prism");
    let request = if let Some((point, distance)) = asked {
        let vertex = vertex_at(&body, point)?;
        Some((vertex, distance))
    } else {
        None
    };
    {
        let mut session = FilletSession::new(k, &mut body)?;
        let generators = vec![FilletSurfaceGeneratorType::Circular; edges.len()];
        session.prepare_per_edge_constant_radius(k, edges, radii, &generators, 1, 1.)?;
        if let Some((vertex, distance)) = request {
            session.set_set_back_fill(vertex, distance, 0., false);
        }
        session.create_corners(k, None)?;
        let stations = if emit_shell || matches!(name, "cone-frustum" | "sphere-insertion") {
            let id = session.fillet_corners()?.into_iter().find(|&id| session.corner(id).is_ok_and(|corner|
                corner.setback.is_some())).ok_or("missing curved stations")?;
            let ring = session.corner(id)?.all_eus.as_deref().ok_or("missing setback edge ring")?;
            let order: Vec<_> = ring.iter().map(|&edge_use| {
                let edge = edgeuse::edge(session.target(), edge_use)?.ok_or("missing setback edge")?;
                edges.iter().position(|&original| original == edge).ok_or("setback edge outside the selected ring").map_err(Into::into)
            }).collect::<Result<_, Box<dyn Error>>>()?;
            Some((id, order))
        } else {
            None
        };
        session.do_filleting(k, None)?;
        if let Some((id, order)) = stations {
            let data = session.corner(id)?.setback.as_ref().ok_or("missing completed setback")?;
            let mut by_edge = vec![[0.; 3]; edges.len()];
            for (i, input) in order.into_iter().enumerate() {
                by_edge[input] = [data.least[i], data.room[i], data.setbacks[i]];
            }
            print!("{name}-stations");
            for value in by_edge.into_iter().flatten() {
                print!("\t{value:.17e}");
            }
            println!();
        }
    }
    if matches!(name, "cone-frustum-insertion" | "sphere-insertion") {
        return emit_prepared_shell(k, name, &mut body);
    }
    let mut definition = None;
    for &id in body.face_list() {
        let Some(surface) = face::surface(&body, id)? else { continue };
        if !matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) {
            continue;
        }
        if let CornerRecord::Setback(record) = corner_to_record(k, surface)? {
            definition = Some(record);
            break;
        }
    }
    let record = definition.ok_or_else(|| format!("{name}: missing setback definition"))?;
    if record.order != 1 || record.convex != (name != "d-pocket") || record.faces.len() != 3 || record.rounds.len() != 3 {
        return Err(format!("{name}: unexpected setback definition").into());
    }
    println!("{name}-tolerance\t{:.17e}", record.tol);
    let mut faces = Vec::new();
    let vector = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
    for (i, f) in record.faces.iter().enumerate() {
        let mut face = Face::plane(vector(f.point), vector(f.normal));
        let mut kind = 0;
        if let Some(q) = f.quadric {
            (kind, face.kind) = match q.kind {
                QuadricKindRecord::Cylinder => (1, FaceKind::Cylinder),
                QuadricKindRecord::Cone => (2, FaceKind::Cone),
                QuadricKindRecord::Sphere => (3, FaceKind::Sphere),
            };
            face.axis = vector(q.axis);
            face.radius = q.radius;
            face.slope = q.slope;
            face.side = q.side;
        }
        print!("{name}-face-{i}\t{kind}");
        for value in f.point.into_iter().chain(f.normal)
            .chain([face.axis.x, face.axis.y, face.axis.z, face.radius, face.slope, face.side]) {
            print!("\t{value:.17e}");
        }
        println!();
        faces.push(face);
    }
    let mut surfaces = Vec::new();
    for (i, round) in record.rounds.iter().enumerate() {
        let form = match &round.surface {
            SupportRecord::Nurbs { form, .. } => form,
            SupportRecord::Blend(blend) => &blend.net,
        };
        let net = read_net(form)?;
        emit_net(&format!("{name}-input-{i}"), &net)?;
        println!("{name}-settings-{i}\t{}\t{:.17e}\t{}", u8::from(round.along_u), round.end, u8::from(round.corner_above));
        surfaces.push(Surface::from(net));
    }
    let rounds: Vec<_> = record.rounds.iter().zip(&surfaces).map(|(r, surface)| Round {
        surface,
        along: if r.along_u { SurfParamType::U } else { SurfParamType::V },
        end: r.end,
        corner_above: r.corner_above,
    }).collect();
    let fill = fill_hole(k, &faces, &rounds, 1, record.tol).map_err(|e| format!("{name} fill: {e:?}"))?;
    if fill.patches.len() != 6 {
        return Err(format!("{name}: expected six patches").into());
    }
    println!("{name}-degree\t{}", fill.degree);
    print!("{name}-cycle");
    for ((r, f), rev) in fill.round.iter().zip(&fill.face).zip(&fill.reversed) {
        print!("\t{r}\t{f}\t{}", u8::from(*rev));
    }
    println!();
    for (i, patch) in fill.patches.iter().enumerate() {
        emit_net(&format!("{name}-patch-{i}"), patch)?;
    }
    if emit_shell {
        emit_prepared_shell(k, name, &mut body)?;
    }
    Ok(())
}

fn vertex_at(body: &Brep, point: Point3) -> Result<solidcore::topology::VertexId, Box<dyn Error>> {
    body.vertices().ids().find(|&id| body.vertex(id).is_ok_and(|v| v.point.distance(point) < 1e-9))
        .ok_or_else(|| "missing requested corner".into())
}

fn read_setback_limit(k: &mut Kernel, body: &mut Brep, edges: &[EdgeId], radii: &[f64],
    corner: Point3, asked: f64, expected: SetbackTooLongWhy) -> Result<(f64, f64), Box<dyn Error>> {
    let vertex = vertex_at(body, corner)?;
    let mut session = FilletSession::new(k, body)?;
    let generators = vec![FilletSurfaceGeneratorType::Circular; edges.len()];
    session.prepare_per_edge_constant_radius(k, edges, radii, &generators, 1, 1.)?;
    session.set_set_back_fill(vertex, asked, 0., false);
    session.create_corners(k, None)?;
    let at = session.fillet_corners()?.into_iter().find(|&id| session.corner(id).is_ok_and(|c| c.vertex == Some(vertex)))
        .ok_or("missing corner for setback limit")?;
    match session.do_filleting(k, None) {
        Err(SolidError::BlendRefused {
            refusal: BlendRefusal::SetbackTooLong { vertex: declined, largest, why },
            ..
        }) if declined == vertex && why == expected => Ok((largest, session.corner(at)?.approx_tol_3d)),
        result => Err(format!("expected the native setback limit: {result:?}").into()),
    }
}

fn emit_prepared_shell(k: &mut Kernel, name: &str, body: &mut Brep) -> Result<(), Box<dyn Error>> {
    stitch_and_orient(k, body, &StitchAndOrientOptions::default())?;
    let errors = check_brep(k, body, CheckLevel::Level2)?;
    if !errors.lines().is_empty() {
        return Err(format!("{name}: the native body does not pass Level2").into());
    }
    let area = brep_area(k, body, 1e-7)?;
    let volume = brep_volume_default(k, body, 1e-7)?;
    let (closed, _) = to_record(k, body).map_err(|err| format!("{name} closed record: {err:?}"))?;
    println!("{name}-closed\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
        closed.vertices.len(), closed.edges.len(), closed.faces.len());
    if name == "sphere-insertion" {
        print!("{name}-face-areas");
        for id in body.face_list().to_vec() {
            print!("\t{:.17e}", face_area(k, body, id, 1e-7)?);
        }
        println!();
    }

    let mut patches = Vec::new();
    for &id in body.face_list() {
        let Some(surface) = face::surface(body, id)? else { continue; };
        if matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) &&
            matches!(corner_to_record(k, surface)?, CornerRecord::Setback(_))
        {
            patches.push(id);
        }
    }
    if patches.len() != 6 {
        return Err(format!("{name}: expected six faces to remove").into());
    }
    let was_editable = body.editing_enabled();
    body.set_editing_enabled(true);
    let removed = remove_faces(k, body, true, &patches);
    body.set_editing_enabled(was_editable);
    removed.map_err(|err| format!("{name} patch removal: {err:?}"))?;
    let (kept, _) = to_record(k, body).map_err(|err| format!("{name} kept record: {err:?}"))?;
    if kept.faces.len() + patches.len() != closed.faces.len() ||
        kept.edges.iter().filter(|edge| edge.uses.len() == 1).count() != 9 {
        return Err(format!("{name}: the kept shell has a different opening").into());
    }
    println!("{name}-prepared\t{}", serde_json::to_string(&kept)?);
    Ok(())
}

fn read_net(form: &NurbsSurfaceRecord) -> Result<BSplineSurface, Box<dyn Error>> {
    let read_knots = |full: &[f64]| {
        let mut knots = Vec::new();
        let mut counts = Vec::new();
        for &knot in full {
            if knots.last() == Some(&knot) {
                if let Some(count) = counts.last_mut() {
                    *count += 1;
                }
            } else {
                knots.push(knot);
                counts.push(1);
            }
        }
        (knots, counts)
    };
    let (u_knots, u_multiplicities) = read_knots(&form.u_knots);
    let (v_knots, v_multiplicities) = read_knots(&form.v_knots);
    let points: Vec<_> = form.points.iter().enumerate().map(|(i, p)| {
        let w = form.weights.as_ref().map_or(1., |weights| weights[i]);
        Point3::new(p[0] / w, p[1] / w, p[2] / w)
    }).collect();
    Ok(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: form.u_degree as usize,
        v_degree: form.v_degree as usize,
        control_points: &points,
        form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &u_multiplicities,
        v_multiplicities: &v_multiplicities,
        u_knots: &u_knots,
        v_knots: &v_knots,
        knot_type: KnotType::Unspecified,
        weights: form.weights.as_deref(),
        uv_domain: None,
    })?)
}
