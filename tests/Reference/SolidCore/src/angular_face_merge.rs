use solidcore::{
    Kernel, Vec2, Vec3, geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, tol::USE_DEFAULT}, kernel::UpstreamFixes,
    surface::cone::Cone,
    surface::surface::Surface, topology::{brep::{p1::edges, p3::new_brep, sheet::{face_on, sheet_on}},
        edge::{end_vertex, edgeuses, start_vertex}, edgeuse::p1::{edge_is_lamina, face}, vertex::point},
};
use solidcore_ops::{Body, session, stitch::{merge_faces, sew}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, angles, upper, full_chart, tangent, phase) in [
        ("cylinder-sector", [20., 150., 280.], 2., false, false, [0., 0.]),
        ("cylinder-turn", [0., 180., 360.], 2., false, false, [0., 0.]),
        ("cone-turn", [0., 170., 360.], 3., false, false, [0., 0.]),
        ("cylinder-interior", [20., 150., 280.], 2., true, false, [0., 0.]),
        ("cone-interior", [20., 150., 280.], 3., true, false, [0., 0.]),
        ("rotated-cylinder-interior", [20., 150., 280.], 2., true, false, [0., 90.]),
        ("rotated-cone-interior", [20., 150., 280.], 3., true, false, [0., 90.]),
        ("rotated-cylinder-turn", [0., 180., 360.], 2., true, false, [-60., 120.]),
        ("distinct-cylinders", [20., 150., 280.], 2., true, true, [0., 0.]),
    ] {
        let a = panel(&mut k, Vec3::ZERO, 2., upper, [angles[0], angles[1]], phase[0], full_chart)?;
        let common = angles[1].to_radians();
        let (origin_b, lower_b, upper_b) = if tangent { (Vec3::new(-common.cos(), -common.sin(), 0.), 3., 3.) }
            else { (Vec3::ZERO, 2., upper) };
        let b = panel(&mut k, origin_b, lower_b, upper_b, [angles[1], angles[2]], phase[1], full_chart)?;
        for (suffix, retain) in [("merged", false), ("preserved", true)] {
            let joined = sew(&[&a, &b], 1e-6)?.body;
            if !retain { summarize(&format!("{key}-sewn"), &joined)?; }
            let (record, order) = joined.to_record()?;
            let keep: Vec<_> = record.edges.iter().enumerate().filter(|(_, edge)|
                edge.uses.len() == 2 && edge.uses[0].face != edge.uses[1].face).map(|(i, _)| i).collect();
            let result = merge_faces(joined, &order, if retain { &keep } else { &[] })?;
            summarize(&format!("{key}-{suffix}"), &result)?;
            if key == "rotated-cylinder-turn" && !retain {
                let held = result.kernel();
                for id in edges(&held, None)? {
                    if let [first, _, second, _] = edgeuses(&held, id, None, None)?.as_slice() {
                        if face(&held, *first)? == face(&held, *second)? {
                            let a = point(&held, start_vertex(&held, id)?.ok_or("missing seam start")?)?;
                            let b = point(&held, end_vertex(&held, id)?.ok_or("missing seam end")?)?;
                            let (lower, upper) = if a.z < b.z { (a, b) } else { (b, a) };
                            println!("{key}-seam\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                                lower.x, lower.y, lower.z, upper.x, upper.y, upper.z);
                        }
                    }
                }
            }
        }
    }
    Ok(())
}

fn panel(k: &mut Kernel, origin: Vec3, lower: f64, upper: f64, [from, to]: [f64; 2], phase: f64, full_chart: bool) -> solidcore::Result<Body> {
    let mut frame = Axis2Placement::default();
    let (sin, cos) = phase.to_radians().sin_cos();
    frame.set_canonical(origin, Vec3::new(cos, sin, 0.), Vec3::new(-sin, cos, 0.))?;
    let mut support = if lower == upper { Cone::create_canonical_cylinder(k, &frame, lower)? }
        else { Cone::create_canonical(k, &frame, lower, upper, 3., false, false)? };
    if full_chart {
        support.adjust_step_uv_domain(k, &Extent2d::from_bounds(0., 0., 360., 3.))?;
        let begin = support.convert_uv_from_step_to_nurbs(k, Vec2::new(from - phase, 0.))?;
        let end = support.convert_uv_from_step_to_nurbs(k, Vec2::new(to - phase, 3.))?;
        let mut sheet = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
        sheet.set_tolerance(1e-6);
        let bounds = Extent2d::from_bounds(begin.x, begin.y, end.x, end.y);
        face_on(k, &mut sheet, Surface::from(support), &bounds)?;
        sheet.refresh_cached_topology();
        return Ok(Body::from_kernel(sheet));
    }
    support.adjust_step_uv_domain(k, &Extent2d::from_bounds(from, 0., to, 3.))?;
    let (sheet, _) = sheet_on(k, Surface::from(support), 1e-6)?;
    Ok(Body::from_kernel(sheet))
}

fn summarize(name: &str, body: &Body) -> Result<(), Box<dyn Error>> {
    let [f, e, v] = body.counts()?;
    let (open, seams) = {
        let held = body.kernel();
        let mut open = 0;
        let mut seams = 0;
        for edge in edges(&held, None)? {
            if edge_is_lamina(&held, edge)? { open += 1; continue; }
            if let [first, _, second, _] = edgeuses(&held, edge, None, None)?.as_slice() {
                if face(&held, *first)? == face(&held, *second)? { seams += 1; }
            }
        }
        (open, seams)
    };
    println!("{name}\t{f}\t{e}\t{v}\t{open}\t{seams}\t{:.17e}", body.area(1e-8)?);
    Ok(())
}
