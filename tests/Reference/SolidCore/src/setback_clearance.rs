// Replays on_face.rs and the bore regression in issue_2343_curved_setback.rs.
use solidcore::{
    Brep, Kernel, SolidError,
    blend::{
        blend_corner::on_face::{Clearance, Hom, clear_of},
        blend_refusal::{BlendRefusal, SetbackTooLongWhy},
        fillet_executive::session::FilletSession,
        fillet_solver::p1::FilletSurfaceGeneratorType,
    },
    boolean::api_brep::boolean_difference,
    curve::{curve::Curve, ellipse::Ellipse},
    geom::{axis2_placement::Axis2Placement, extent1d::Extent1d},
    kernel::UpstreamFixes,
    math::{Point2, Point3, Vec3},
    primitive::{api_curves::create_line_segment, api_primitives::create_cylinder},
    query::api_queries::edge_closest_point,
    surface::procedural_blend::{BlendRef, convert::corner_to_record, record::CornerRecord},
    sweep::api_brep::create_linear_sweep,
    topology::{
        brep::{p5::{StitchAndOrientOptions, stitch_and_orient}, validation::{CheckLevel, check_brep}},
        face,
    },
};
use std::error::Error;

pub(super) fn emit() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let near = 2f64.sqrt() * (10. + 1e-3);
    let cross = 2f64.sqrt() * (10. - 1e-3);
    let tangent = 2f64.sqrt() * 10.;
    let short = line([0., 0., 0.], [1., 1., 0.]);
    let arc = vec![quarter(0., 10.)];
    let far = vec![quarter(100., 1.)];
    let mut bad = far.clone();
    bad[0][1][3] = 0.;
    for (key, first, other, gap) in [
        ("clearance-near-clear", line([near, 0., 0.], [0., near, 0.]), &arc, 0.9e-3),
        ("clearance-near-refuse", line([near, 0., 0.], [0., near, 0.]), &arc, 1.1e-3),
        ("clearance-cross", line([cross, 0., 0.], [0., cross, 0.]), &arc, 0.),
        ("clearance-tangent", line([tangent, 0., 0.], [0., tangent, 0.]), &arc, 1e-10),
        ("clearance-far", short.clone(), &far, 1e-6),
        ("clearance-weight", short, &bad, 1e-6),
    ] {
        let decision = clear_of(&k, &first, other, gap)?;
        println!("{key}\t{}", u8::from(decision == Clearance::Clear));
    }

    emit_bore("clearance-bore-inside", 6.7, 3., false)?;
    emit_bore("clearance-bore-outside", 6.3, 2.7, true)
}

fn line(a: [f64; 3], b: [f64; 3]) -> Vec<Hom> {
    vec![[a[0], a[1], a[2], 1.], [b[0], b[1], b[2], 1.]]
}

fn quarter(x: f64, r: f64) -> Vec<Hom> {
    let w = 0.5f64.sqrt();
    vec![[x + r, 0., 0., 1.], [(x + r) * w, r * w, 0., w], [x, r, 0., 1.]]
}

fn emit_bore(name: &str, x: f64, y: f64, accepted: bool) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut body = d_prism(&mut k, 8., 20.)?;
    let r = 0.15;
    let cylinder = create_cylinder(&mut k, Point3::new(x, y, -1.), r, 22.)?;
    body = boolean_difference(&mut k, body, cylinder)?;
    let vertex = Point3::new(8., 6., 20.);
    let picks = [Point3::new(8., 0., 20.), Point3::new(8., 6., 5.), Point3::new(-10., 0., 20.)];
    let edges: Vec<_> = picks.into_iter().map(|p| {
        body.edge_list().iter().copied().filter_map(|edge| edge_closest_point(&k, &body, edge, p).ok()
            .map(|solution| (solution.closest.distance, edge)))
            .min_by(|a, b| a.0.total_cmp(&b.0)).filter(|(distance, _)| *distance < 0.1).map(|(_, edge)| edge)
            .ok_or("missing selected D-prism edge")
    }).collect::<Result<_, _>>()?;
    let vid = body.vertices().ids().find(|&id| body.vertex(id).is_ok_and(|value| value.point.distance(vertex) < 1e-9))
        .ok_or("missing D-prism corner")?;
    let asked = 7.5;
    let (result, tolerance) = {
        let mut s = FilletSession::new(&mut k, &mut body)?;
        s.prepare_per_edge_constant_radius(&mut k, &edges, &[1., 1.5, 2.], &[FilletSurfaceGeneratorType::Circular; 3], 1, 1.)?;
        s.set_set_back_fill(vid, asked, 0., false);
        s.create_corners(&mut k, None)?;
        let at = s.fillet_corners()?.into_iter().find(|&id| s.corner(id).is_ok_and(|corner| corner.vertex == Some(vid)))
            .ok_or("missing prepared D-prism corner")?;
        let result = s.do_filleting(&mut k, None);
        (result, s.corner(at)?.approx_tol_3d)
    };
    let largest = match result {
        Ok(()) if accepted => {
            stitch_and_orient(&mut k, &mut body, &StitchAndOrientOptions::default())?;
            if !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
                return Err("invalid D-prism with external bore".into());
            }
            let angle = 0.8f64.acos() + asked / 10.;
            let radial = Vec3::new(angle.cos(), angle.sin(), 0.);
            let stations = [
                (vertex - Vec3::Y * asked, Vec3::Y),
                (vertex - Vec3::Z * asked, Vec3::Z),
                (radial * 10., Vec3::Z.cross(radial)),
            ];
            let mut known = [false; 3];
            for &id in body.face_list() {
                let Some(surface) = face::surface(&body, id)? else { continue };
                if !matches!(surface.procedural_blend(), Some(BlendRef::Corner { .. })) {
                    continue;
                }
                let CornerRecord::Setback(record) = corner_to_record(&k, surface)? else { continue };
                if record.patch >= 3 {
                    continue;
                }
                // Stitching may transpose the patch chart. Locate its section by the station plane.
                let dom = surface.natural_uv_domain_if_built();
                let (lo, hi) = (dom.min(), dom.max());
                let mid = (lo + hi) * 0.5;
                for boundary in [
                    [lo, Point2::new(lo.x, mid.y), Point2::new(lo.x, hi.y)],
                    [Point2::new(hi.x, lo.y), Point2::new(hi.x, mid.y), hi],
                    [lo, Point2::new(mid.x, lo.y), Point2::new(hi.x, lo.y)],
                    [Point2::new(lo.x, hi.y), Point2::new(mid.x, hi.y), hi],
                ] {
                    let samples = boundary.map(|uv| surface.evaluate_point(&k, uv));
                    let [a, b, c] = samples;
                    let points = [a?, b?, c?];
                    let Some(i) = stations.iter().position(|&(origin, normal)| points.iter().all(|&p|
                        (p - origin).dot(normal).abs() <= tolerance)) else { continue };
                    if known[i] {
                        return Err("repeated native D-prism end section".into());
                    }
                    known[i] = true;
                    print!("clearance-bore-end-{i}");
                    for point in points {
                        print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
                    }
                    println!();
                }
            }
            if !known.into_iter().all(|seen| seen) {
                return Err("expected all three native D-prism end sections".into());
            }
            asked
        }
        Err(SolidError::BlendRefused {
            refusal: BlendRefusal::SetbackTooLong { vertex, largest, why: SetbackTooLongWhy::PieceHoldsEdge }, ..
        }) if !accepted && vertex == vid => largest,
        other => return Err(format!("{name}: unexpected setback result: {other:?}").into()),
    };
    println!("{name}\t{x:.17e}\t{y:.17e}\t{r:.17e}\t{asked:.17e}\t{tolerance:.17e}\t{}\t{largest:.17e}", u8::from(accepted));
    Ok(())
}

pub(super) fn d_prism(k: &mut Kernel, flat: f64, height: f64) -> Result<Brep, Box<dyn Error>> {
    d_prism_at(k, Point3::ZERO, 10., flat, height)
}

pub(super) fn d_prism_at(k: &mut Kernel, base: Point3, radius: f64, flat: f64, height: f64) -> Result<Brep, Box<dyn Error>> {
    let half_chord = (radius * radius - flat * flat).sqrt();
    let chord = Curve::from(create_line_segment(base + Vec3::new(flat, -half_chord, 0.), base + Vec3::new(flat, half_chord, 0.))?);
    let angle = (flat / radius).acos();
    let x = Vec3::new(angle.cos(), angle.sin(), 0.);
    let frame = Axis2Placement::new(base, x, Vec3::Z.cross(x));
    let interval = Extent1d::from_min_max(0., (std::f64::consts::TAU - 2. * angle).to_degrees());
    let arc = Curve::from(Ellipse::create_canonical_circle(k, &frame, radius, Some(&interval), None)?);
    Ok(create_linear_sweep(k, &[Some(&chord), Some(&arc)], Vec3::Z, height, true)?)
}
