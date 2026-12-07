use solidcore::{
    Brep, EdgeId, Kernel, Point3, VertexId,
    blend::{
        fillet_corner::{
            p1::{check_face_complimentary_corner_concavity, face_by_two_edgeuses},
            topology::nx1_end::find_surface_extension_dist_at_corner,
        },
        fillet_executive::session::{FilletSession, SolverObject},
        fillet_geom::p1::{FilletBrep, FilletSolverId, FilletVertexType},
        fillet_standard_solver::p1::{ConstantDistanceFs, ConstantRadiusFs, FilletLaw, FilletLawKind, VariableRadiusFs},
    },
    boolean::api_brep::{boolean_difference, boolean_union},
    math::Point2,
    nurbs::{b_spline_surface_n_lib::p2::EvaluateFlags, knots::Side},
    primitive::api_primitives::{create_box, create_cylinder},
    query::api_queries::edge_closest_point,
    surface::{extend::Continuity, side::BoxSide, surface::Surface},
    topology::{
        EdgeuseId, edge, edgeuse::{p1 as eu, p2::is_convex_radial_sector, p3::{BinormalOptions, evaluate_binormal}},
        vertexuse,
    },
};
use solidcore_convert::brep::to_record;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    run_cases(Probe::Roles)
}

pub(super) fn run_extension() -> Result<(), Box<dyn std::error::Error>> {
    run_cases(Probe::Extension)
}

pub(super) fn run_intersection() -> Result<(), Box<dyn std::error::Error>> {
    run_cases(Probe::Intersection)
}

pub(super) fn run_executive() -> Result<(), Box<dyn std::error::Error>> {
    run_cases(Probe::Executive)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Probe { Roles, Extension, Intersection, Executive }

fn run_cases(probe: Probe) -> Result<(), Box<dyn std::error::Error>> {
    let mut kernel = Kernel::default();
    // The sharp side of the notched box from fork_cae8618_l_box_corner_patch.
    let stock = create_box(&mut kernel, Point3::ZERO, 60., 40., 20.)?;
    let cut = create_box(&mut kernel, Point3::new(40., 20., 10.), 30., 30., 20.)?;
    let mut sharp = boolean_difference(&mut kernel, stock, cut)?;
    capture(&mut kernel, "sharp-notch", &mut sharp, Point3::new(60., 20., 10.),
        [Point3::new(50., 20., 10.), Point3::new(60., 30., 10.), Point3::new(60., 20., 15.)], probe)?;
    if matches!(probe, Probe::Intersection | Probe::Executive) { return Ok(()); }

    // The tangent side of the original WR-597 block and cylinder.
    let block = create_box(&mut kernel, Point3::new(0., -10., 0.), 40., 20., 15.)?;
    let cylinder = create_cylinder(&mut kernel, Point3::new(40., 0., 0.), 10., 30.)?;
    let mut tangent = boolean_union(&mut kernel, block, cylinder)?;
    capture(&mut kernel, "tangent-seam", &mut tangent, Point3::new(40., -10., 15.),
        [Point3::new(20., -10., 15.), Point3::new(30., 0., 15.), Point3::new(40., -10., 7.5)], probe)?;
    Ok(())
}

fn capture(k: &mut Kernel, name: &str, body: &mut Brep, corner: Point3, picks: [Point3; 3], probe: Probe)
    -> Result<(), Box<dyn std::error::Error>>
{
    body.refresh_cached_topology();
    let vertex = body.vertex_list().iter().copied()
        .find(|id| body.vertex(*id).is_ok_and(|v| v.point.distance(corner) < 1e-8))
        .ok_or("missing corner vertex")?;
    let edges = [
        edge_through(k, body, vertex, picks[0])?,
        edge_through(k, body, vertex, picks[1])?,
        edge_through(k, body, vertex, picks[2])?,
    ];
    if probe == Probe::Executive {
        return capture_executive(k, name, body, vertex, edges);
    }
    let mut occurrences = Vec::new();
    for id in edges {
        let uses = edge::edgeuses(body, id, None, None)?;
        let outgoing = uses.into_iter().find(|id| {
            let face = eu::faceuse(body, *id).ok().flatten();
            let region = face.and_then(|face| eu::faceuse_region(body, face).ok().flatten());
            let material = region.is_some_and(|region| body.region(region).is_ok_and(|r| r.is_void() == 0));
            material && matches!(eu::vertexuse(body, *id), Ok(Some(vu))
                if vertexuse::vertex(body, vu).ok().flatten() == Some(vertex))
        });
        occurrences.push(outgoing.ok_or("edge has no outgoing material use at the corner")?);
    }
    let [a, b, side] = occurrences.as_slice() else { return Err("expected three uses".into()) };
    let ca = is_convex_radial_sector(k, body, *a, 5, false, 0.)?;
    let cb = is_convex_radial_sector(k, body, *b, 5, false, 0.)?;
    if ca == cb { return Err("the selected edges do not have opposite convexity".into()); }
    let sc = is_convex_radial_sector(k, body, *side, 5, false, 0.)?;
    let partner = eu::radial(body, *side)?.ok_or("missing side partner")?;
    let interval = edge::interval(body, edges[2])?;
    let t = if edge::start_vertex(body, edges[2])? == Some(vertex) { interval.min() } else { interval.max() };
    let options = BinormalOptions::default();
    let normal = evaluate_binormal(k, body, *side, t, false, &options)?.face_normal;
    let other = evaluate_binormal(k, body, partner, t, false, &options)?.face_normal;
    let tangent = normal.dot(other) > 0. && normal.is_parallel_to(other, 0.1);
    let convex = if ca { *a } else { *b };
    let cross_convex = if tangent {
        !check_face_complimentary_corner_concavity(k, body, vertex, convex, *side, None)?
    } else {
        sc
    };
    let first_crosses = ca == cross_convex;
    if probe != Probe::Roles {
        let (crossing, extending) = if first_crosses { (*a, *b) } else { (*b, *a) };
        let face = face_by_two_edgeuses(body, Some(*side), Some(crossing), None)?.ok_or("missing support face")?;
        let support = body.face(face)?.surface.clone().ok_or("missing side support")?;
        if probe == Probe::Intersection {
            return super::mixed_corner_rail_intersection::capture(k, body, vertex, extending, *side, face, &support);
        }
        return capture_extensions(k, name, body, vertex, extending, &support);
    }
    println!("{name}\t{}\t{}\t{}\t{}\t{}", u8::from(ca), u8::from(cb), u8::from(sc),
        u8::from(tangent), u8::from(first_crosses));
    let (record, _) = to_record(k, body).map_err(|e| format!("{name}: {e:?}"))?;
    println!("{name}-body\t{}", serde_json::to_string(&record)?);
    Ok(())
}

fn capture_executive(k: &mut Kernel, name: &str, body: &mut Brep, vertex: VertexId, edges: [EdgeId; 3])
    -> Result<(), Box<dyn std::error::Error>>
{
    let mut session = FilletSession::new(k, body)?;
    session.prepare_constant_radius_edges(k, &edges[..2], 2., 1, 1, 1.)?;
    session.create_corners(k, None)?;
    let id = session.fillet_corners()?.into_iter()
        .find(|&id| session.corner(id).is_ok_and(|c| c.vertex == Some(vertex)))
        .ok_or("missing executive corner")?;
    session.make_corner_topology(k, id)?;
    let pseudo = session.pseudo_brep();
    let corner = session.corner(id)?;
    let rail_edge = |kind| -> Result<EdgeId, Box<dyn std::error::Error>> {
        let fv = corner.vertices.iter().copied()
            .find(|&v| pseudo.fillet_vertex(v).is_ok_and(|f| f.fillet_vertex_type() == kind))
            .ok_or("missing executive rail vertex")?;
        let geoms = pseudo.vertex_fillet_geoms(fv)?;
        let [geom] = geoms.as_slice() else { return Err("expected a single round at the side vertex".into()); };
        let sid = pseudo.geom(*geom)?.fillet_solver().ok_or("missing solver")?;
        let use_id = session.solver(sid)?.base().edgeuse(0)?.ok_or("missing solver edge use")?;
        Ok(eu::edge(session.target(), use_id)?.ok_or("missing solver edge")?)
    };
    let crossing = rail_edge(FilletVertexType::RailXEdgeuse)?;
    let extending = rail_edge(FilletVertexType::RailXExtendedEdgeuse)?;
    if !((crossing == edges[0] && extending == edges[1]) || (crossing == edges[1] && extending == edges[0])) {
        return Err("the executive did not use the two expected source edges".into());
    }
    println!("{name}\t{}", u8::from(crossing == edges[0]));
    Ok(())
}

fn capture_extensions(k: &Kernel, name: &str, body: &mut Brep, corner: VertexId, extending: EdgeuseId, support: &Surface)
    -> Result<(), Box<dyn std::error::Error>>
{
    let original = rectangle_bounds(k, support)?;
    for (kind, reversed) in [("radius", false), ("distance", false), ("variable", false), ("reversed", true)] {
        let mut pseudo = FilletBrep::new();
        let id = FilletSolverId(0);
        let mut solver = match kind {
            "radius" => SolverObject::ConstantRadius(Box::new(ConstantRadiusFs::from_edgeuse(
                k, body, &mut pseudo, id, 1e-6, 0.01, 0.007, 0.5, 1.25, extending)?)),
            "distance" => SolverObject::ConstantDistance(Box::new(ConstantDistanceFs::from_edgeuse(
                k, body, &mut pseudo, id, 1e-6, 0.01, 0.007, 0.75, extending)?)),
            _ => {
                let law = FilletLaw::new(FilletLawKind::Linear { start_radius: 0.4, end_radius: 1.1 });
                SolverObject::VariableRadius(Box::new(VariableRadiusFs::from_edgeuse(
                    k, body, &mut pseudo, id, 1e-6, 0.01, 0.007, 0., extending, law, reversed)?))
            }
        };
        let distance = find_surface_extension_dist_at_corner(body, extending, &mut solver, corner)?;
        let refined = support.extended_sides(k, &BoxSide::ALL, Continuity::Tangent, distance)?;
        let extended = refined.surface.copy_and_add_analytics(k)?;
        let result = rectangle_bounds(k, &extended)?;
        print!("{name}-{kind}\t{distance:.17e}");
        for value in original.into_iter().chain(result) {
            print!("\t{value:.17e}");
        }
        println!();
    }
    Ok(())
}

fn rectangle_bounds(k: &Kernel, surface: &Surface) -> solidcore::Result<[f64; 6]> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let lo = domain.min();
    let hi = domain.max();
    let options = EvaluateFlags { u_side: Side::Left, v_side: Side::Left, only_upper_half: false, non_zero_tangents: false };
    let mut bounds = [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
    for (u, v) in [(lo.x, lo.y), (hi.x, lo.y), (lo.x, hi.y), (hi.x, hi.y)] {
        let p = surface.evaluate_simple(k, Point2::new(u, v), 0, 0, options)?[0][0];
        for (i, value) in [p.x, p.y, p.z].into_iter().enumerate() {
            bounds[i] = bounds[i].min(value);
            bounds[i + 3] = bounds[i + 3].max(value);
        }
    }
    Ok(bounds)
}

fn edge_through(k: &Kernel, body: &Brep, vertex: VertexId, point: Point3) -> Result<EdgeId, Box<dyn std::error::Error>> {
    for &id in body.edge_list() {
        let (start, end) = edge::start_end_vertices(body, id)?;
        if (start == Some(vertex) || end == Some(vertex)) && edge_closest_point(k, body, id, point)?.closest.distance < 1e-7 {
            return Ok(id);
        }
    }
    Err(format!("could not locate an edge at {point:?}").into())
}
