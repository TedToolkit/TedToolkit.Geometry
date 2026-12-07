use solidcore::blend::blend_corner::{join_gap::{join_tolerance_deg, overlap_gap, rail_curvature, sagitta, EdgeBend, JoinBlend},
    join_within_xsect_tolerance_deg, BlendCornerEvent};
use solidcore::blend::fillet_executive::session::FilletSession;
use solidcore::blend::fillet_custom_solver::{OffsetSurface, SurfaceId};
use solidcore::blend::fillet_solver::p1::{FilletSolver, FilletSurfaceGeneratorType, OffsetSurfaceSlot};
use solidcore::curve::curve::Curve;
use solidcore::geom::certified::Bounded;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::nurbs::b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData};
use solidcore::primitive::api_curves::create_line_segment;
use solidcore::surface::surface::Surface;
use solidcore::sweep::api_brep::create_linear_sweep;
use solidcore::topology::brep::p5::{stitch_and_orient, StitchAndOrientOptions};
use solidcore::topology::brep::validation::{check_brep, CheckLevel};
use solidcore::topology::{edge, edgeuse::p1 as eu, vertex};
use solidcore::{Brep, Kernel, Point3, Vec3};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "blend reference worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (key, angle, convex, draft, down, reach) in [
        ("convex-near", 0.00115, true, 0., 1., 1.),
        ("convex-in", 0.35, true, 0., 1., 1.),
        ("convex-out", 0.375, true, 0., 1., 1.),
        ("curved-in", 0.35, true, 0., 1., 1.),
        ("concave-near", 0.00114, false, 0., 1., 1.),
        ("concave-out", 0.00115, false, 0., 1., 1.),
        ("unequal-down", 0.35, true, 0., 0.99, 1.),
        ("unequal-reach", 0.35, true, 0., 1., 0.99),
        ("tilted", 0.35, true, 0.1, 1., 1.),
    ] {
        let (mut b, v, e1, e2, side) = plate(&mut k, angle, convex, draft, key == "curved-in")?;
        let make = |e| -> solidcore::Result<JoinBlend> {
            let use0 = edge::edgeuses(&b, e, None, None)?[0];
            let use1 = eu::radial(&b, use0)?.unwrap();
            Ok(JoinBlend { eu: use0, faces: [(eu::face(&b, use0)?, 1.), (eu::face(&b, use1)?, 1.)] })
        };
        let first = make(e1)?;
        let mut second = make(e2)?;
        for (face, offset) in &mut second.faces {
            *offset = if first.faces.iter().any(|(common, _)| common == face) { down } else { reach };
        }
        let use_side = edge::edgeuses(&b, side, None, None)?[0];
        let behind = join_within_xsect_tolerance_deg(1., 2e-5, 10.);
        let value = join_tolerance_deg(&k, &mut b, v, [&first, &second], &[first.eu, second.eu, use_side], 2e-5, 10., behind)?;
        row(key, [value.to_radians(), behind.to_radians()]);
        if key == "convex-near" {
            let wrong = join_tolerance_deg(&k, &mut b, v, [&first, &second], &[first.eu, second.eu], 2e-5, 10., behind)?;
            row("wrong-ring", [wrong.to_radians()]);
        }
    }

    let beta = 5.9e-5_f64;
    let exact = |value| Bounded { value, bound: 0. };
    let flat = EdgeBend { curvature: 0., arc: 1. };
    let bent = EdgeBend { curvature: 0.625, arc: 1. };
    for (key, reaches, cosine, sine, bends) in [
        ("straight-gap", [1., 1.], beta.cos(), beta.sin(), [flat, flat]),
        ("bent-gap", [1., 1.], beta.cos(), beta.sin(), [bent, flat]),
        ("unequal-gap", [1., 0.9], 1., 0., [flat, flat]),
        ("short-arc", [1., 1.], beta.cos(), beta.sin(), [EdgeBend { arc: 1e-6, ..flat }, flat]),
        ("folded-rail", [1., 1.], 1., 0., [EdgeBend { curvature: 1., ..flat }, flat]),
    ] {
        let proof = overlap_gap(reaches.map(exact), exact(cosine), exact(sine), bends);
        row(key, proof.map_or(vec![0.], |gap| vec![1., gap.value, gap.bound]));
    }
    row("sagitta", [sagitta(1., 0.499).unwrap(), if sagitta(1., 0.51).is_none() { 1. } else { 0. }]);
    row("rail-curvature", [rail_curvature(0.25, 1.).unwrap(), if rail_curvature(1., 1.).is_none() { 1. } else { 0. }]);
    for (key, angle, convex, generator) in [
        ("section-convex-near", 0.00115, true, FilletSurfaceGeneratorType::Circular),
        ("section-convex", 0.35, true, FilletSurfaceGeneratorType::Circular),
        ("section-curved", 0.35, true, FilletSurfaceGeneratorType::Circular),
        ("section-concave", 0.00114, false, FilletSurfaceGeneratorType::Circular),
        ("section-chamfer", 0.00115, true, FilletSurfaceGeneratorType::Linear),
    ] {
        let (mut body, joint, first, second, _) = plate(&mut k, angle, convex, 0., key == "section-curved")?;
        capture_join_profile(&mut k, &mut body, joint, [first, second], generator, key)?;
    }
    capture_trace_extension(&k)?;
    Ok(())
}

fn capture_join_profile(k: &mut Kernel, body: &mut Brep, joint: solidcore::topology::VertexId,
    edges: [solidcore::topology::EdgeId; 2], generator: FilletSurfaceGeneratorType, key: &str) -> Result<(), Box<dyn Error>>
{
    let origin = vertex::point(body, joint)?;
    {
        let mut scratch = body.clone_standing_for_self()?;
        let mut session = FilletSession::new(k, &mut scratch)?;
        session.prepare_per_edge_constant_radius(k, &edges, &[1.; 2], &[generator; 2], 1, 1.)?;
        session.create_corners(k, None)?;
        let mut is_join = false;
        for id in session.fillet_corners()? {
            let corner = session.corner(id)?;
            is_join |= corner.filleted_vertex() == Some(joint) &&
                corner.blend.is_some_and(|blend| blend.event == BlendCornerEvent::Join);
        }
        if !is_join {
            return Err(format!("{key}: the selected native corner is not a Join").into());
        }
    }
    {
        let mut session = FilletSession::new(k, body)?;
        session.prepare_per_edge_constant_radius(k, &edges, &[1.; 2], &[generator; 2], 1, 1.)?;
        session.do_fillet(k)?;
    }
    stitch_and_orient(k, body, &StitchAndOrientOptions::default())?;
    let faults = check_brep(k, body, CheckLevel::Level2)?.lines();
    if !faults.is_empty() {
        return Err(format!("{key}: the native result is invalid: {faults:?}").into());
    }

    // The two section endpoints occupy the wall and cap respectively, near the original joint.
    let wall = origin + Vec3::new(0., 0., -1.);
    let cap = origin + Vec3::new(0., -1., 0.);
    let mut matches = Vec::new();
    for id in body.edges().ids() {
        let Some(curve) = edge::curve(body, id)? else { continue };
        let interval = edge::interval(body, id)?;
        let a = curve.evaluate_point(k, interval.evaluate(0.))?;
        let b = curve.evaluate_point(k, interval.evaluate(1.))?;
        let reversed = b.distance(wall) < 0.01 && a.distance(cap) < 0.01;
        if reversed || a.distance(wall) < 0.01 && b.distance(cap) < 0.01 {
            if edge::faces(body, id, None)?.len() != 2 {
                return Err(format!("{key}: the section is not shared by two faces").into());
            }
            let mut sample = Vec::new();
            for i in 0..=8 {
                let fraction = f64::from(if reversed { 8 - i } else { i }) / 8.;
                let p = curve.evaluate_point(k, interval.evaluate(fraction))?;
                sample.extend([p.x, p.y, p.z]);
            }
            matches.push((id, sample, reversed));
        }
    }
    if matches.len() != 1 {
        return Err(format!("{key}: found {} shared section candidates", matches.len()).into());
    }
    let (id, sample, reversed) = matches.remove(0);
    row(key, sample);
    if key != "section-curved" {
        let (a, b) = edge::start_end_vertices(body, id)?;
        for (joint_vertex, name) in if reversed { [(b, "wall"), (a, "cap")] } else { [(a, "wall"), (b, "cap")] } {
            for (rail, data) in join_rails(k, body, id, joint_vertex.ok_or("missing shared vertex")?)? {
                row(&format!("{key}-{rail}-{name}"), data);
            }
        }
    }
    Ok(())
}

fn join_rails(k: &Kernel, body: &Brep, section: solidcore::topology::EdgeId, joint: solidcore::topology::VertexId)
    -> Result<Vec<(&'static str, Vec<f64>)>, Box<dyn Error>>
{
    let mut rails = Vec::new();
    let transition_faces = edge::faces(body, section, None)?;
    for id in body.edges().ids() {
        if id == section || !edge::faces(body, id, None)?.iter().any(|f| transition_faces.contains(f)) {
            continue;
        }
        let (a, b) = edge::start_end_vertices(body, id)?;
        let other = if a == Some(joint) { b } else if b == Some(joint) { a } else { None };
        let Some(other) = other else { continue };
        let other_point = vertex::point(body, other)?;
        let delta = other_point.x - vertex::point(body, joint)?.x;
        if delta.abs() < 1. {
            continue;
        }
        let first = delta < 0.;
        let reverse = if first { a == Some(joint) } else { b == Some(joint) };
        let curve = edge::curve(body, id)?.ok_or("missing rail curve")?;
        let interval = edge::interval(body, id)?;
        let mut sample = Vec::new();
        for i in 0..=4 {
            let f = f64::from(if reverse { 4 - i } else { i }) / 4.;
            let p = curve.evaluate_point(k, interval.evaluate(f))?;
            sample.extend([p.x, p.y, p.z]);
        }
        rails.push((if first { "first" } else { "second" }, sample));
    }
    if rails.len() != 2 || rails[0].0 == rails[1].0 {
        return Err("expected one adjacent rail per transition face".into());
    }
    Ok(rails)
}

fn capture_trace_extension(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let plane = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::ZERO, Point3::new(10., 0., 0.), Point3::new(0., 4., 0.), Point3::new(10., 4., 0.),
    )?);
    let domain = plane.natural_uv_domain_with_nurb(k)?;
    let mut solver = FilletSolver::new(1e-6, 1e-3, 1e-6);
    let without_reach = solver.domain_extension(k, Some(&plane), &domain)?;
    row("trace-factor", [without_reach.x, without_reach.y]);
    solver.set_trace_reach(40., [[false, true], [true, true]]);
    let on_other = solver.domain_extension(k, Some(&plane), &domain)?;
    row("trace-both", [on_other.x, on_other.y]);
    let without_surface = solver.domain_extension(k, None, &domain)?;
    row("trace-no-surface", [without_surface.x, without_surface.y]);
    solver.set_surface(0, Some(OffsetSurfaceSlot {
        key: 1,
        surface: OffsetSurface::new(k, 0., plane.clone(), SurfaceId::Free(1), 0)?,
    }))?;
    let along = solver.domain_extension(k, Some(&plane), &domain)?;
    row("trace-across-v", [along.x, along.y]);

    solver.surface_extension_factor = 2.;
    for (key, turn) in [("trace-quarter", 90_f64), ("trace-turnback", 270.), ("trace-closed", 360.)] {
        let step = (turn / 4.).to_radians();
        let w = (step / 2.).cos();
        let mut points = Vec::new();
        let mut weights = Vec::new();
        for i in 0..=8 {
            let a = f64::from(i) * step / 2.;
            let (radius, weight) = if i % 2 == 0 { (3., 1.) } else { (3. / w, w) };
            for z in [0., 4.] {
                points.push(Point3::new(radius * a.cos(), radius * a.sin(), z));
                weights.push(weight);
            }
        }
        let cylinder = Surface::from(BSplineSurface::create_canonical(&CanonicalSurfaceData {
            u_degree: 2, v_degree: 1, control_points: &points, form: BSplineSurfaceForm::Unspecified,
            u_multiplicities: &[3, 2, 2, 2, 3], v_multiplicities: &[2, 2], u_knots: &[0., 0.25, 0.5, 0.75, 1.],
            v_knots: &[0., 1.], knot_type: KnotType::Unspecified, weights: Some(&weights), uv_domain: None,
        })?);
        let bounds = cylinder.natural_uv_domain_with_nurb(k)?;
        let value = solver.domain_extension(k, Some(&cylinder), &bounds)?;
        row(key, [value.x, value.y]);
    }
    Ok(())
}

fn plate(k: &mut Kernel, kink: f64, convex: bool, draft: f64, curved: bool)
    -> solidcore::Result<(Brep, solidcore::topology::VertexId, solidcore::topology::EdgeId, solidcore::topology::EdgeId, solidcore::topology::EdgeId)>
{
    let beta = if convex { -kink } else { kink }.to_radians();
    let (u, n) = ([beta.cos(), beta.sin()], [beta.sin(), -beta.cos()]);
    let bend = if curved { 0.25 } else { 0. };
    let end = Point3::new(50. + 40. * u[0], 40. * u[1] - bend, 0.);
    let p = [Point3::ZERO, Point3::new(50., 0., 0.), end,
        end + Vec3::new(30. * n[0], 30. * n[1], 0.), Point3::new(0., -30., 0.)];
    let mut curves = Vec::new();
    for i in 0..p.len() {
        if i == 1 && curved {
            curves.push(Curve::from(BSplineCurve::create_canonical(&CanonicalData {
                dim: 3, degree: 2, control_points: &[p[i], Point3::new(50. + 20. * u[0], 20. * u[1], 0.), end],
                form: BSplineCurveForm::Unspecified, knot_multiplicities: &[3, 3], knots: &[0., 1.],
                knot_type: KnotType::Unspecified, weights: None, trim: None,
            })?));
        } else {
            curves.push(Curve::from(create_line_segment(p[i], p[(i + 1) % p.len()])?));
        }
    }
    let refs: Vec<_> = curves.iter().map(Some).collect();
    let direction = Vec3::new(0., draft, 1.);
    let shift = direction.unitize()? * 2.;
    let b = create_linear_sweep(k, &refs, direction, 2., true)?;
    let closest_vertex = |at: Point3| b.vertices().ids().find(|&id| (vertex::point(&b, id).unwrap() - at).length() < 1e-9).unwrap();
    let first = closest_vertex(p[0] + shift);
    let v = closest_vertex(p[1] + shift);
    let last = closest_vertex(p[2] + shift);
    let base = closest_vertex(p[1]);
    let between = |a, c| b.edges().ids().find(|&id| {
        let (start, end) = edge::start_end_vertices(&b, id).unwrap();
        start == Some(a) && end == Some(c) || start == Some(c) && end == Some(a)
    }).unwrap();
    let (e1, e2, side) = (between(first, v), between(v, last), between(v, base));
    Ok((b, v, e1, e2, side))
}

fn row(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
