use std::f64::consts::FRAC_1_SQRT_2;

use solidcore::{
    Kernel, Point3, Vec3, blend::fillet_executive::session::FilletSession, curve::curve::Curve,
    kernel::UpstreamFixes, primitive::api_curves::{create_arc, create_line_segment},
    query::api_queries::edge_closest_point, sweep::api_brep::create_linear_sweep,
};
use solidcore_convert::brep::to_record;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    // The short-arc regression in solidcore-ops/tests/blend.rs (#17511).
    let line = |ax, ay, bx, by| create_line_segment(Point3::new(ax, ay, 0.), Point3::new(bx, by, 0.))
        .map(Curve::from);
    let profile = [
        line(0., 0., 30., 0.)?,
        line(30., 0., 30., 20.)?,
        Curve::from(create_arc(Point3::new(20., 20., 0.), 10., 0., 90.)?),
        line(20., 30., 0., 24.)?,
        line(0., 24., 0., 0.)?,
    ];
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let refs: Vec<_> = profile.iter().map(Some).collect();
    let mut body = create_linear_sweep(&mut k, &refs, Vec3::Z, 10., true)?;
    let (record, _) = to_record(&mut k, &mut body).map_err(|e| format!("{e:?}"))?;
    println!("short-arc-body\t{}", serde_json::to_string(&record)?);
    let half = 10. * FRAC_1_SQRT_2;
    let mut edges = Vec::new();
    for pick in [
        Point3::new(15., 0., 10.), Point3::new(30., 10., 10.), Point3::new(20. + half, 20. + half, 10.),
        Point3::new(10., 27., 10.), Point3::new(0., 12., 10.),
    ] {
        let id = body.edges().ids().find(|&id|
            edge_closest_point(&k, &body, id, pick).is_ok_and(|x| x.closest.distance < 1e-8))
            .ok_or("missing top edge")?;
        edges.push(id);
    }
    {
        let mut session = FilletSession::new(&mut k, &mut body)?;
        session.prepare_constant_radius_edges(&mut k, &edges, 8., 1, 1, 1.)?;
        session.do_fillet(&mut k)?;
    }
    let tangent = Vec3::new(-20., -6., 0.).unitize()?;
    let normal = Vec3::Z.cross(tangent);
    let projection = 8. + normal.y * 10.;
    let half_chord = (4. - projection * projection).sqrt();
    let mid = Point3::new(20., 20., 10.) + normal * projection;
    let (near, far) = (mid - tangent * half_chord, mid + tangent * half_chord);
    let find = |target: Point3| {
        body.vertices().ids().filter_map(|id| body.vertex(id).ok().map(|v| v.point))
            .min_by(|a, b| a.distance(target).total_cmp(&b.distance(target)))
            .ok_or("missing rounded vertex")
    };
    let placed = find(near)?;
    let distance = placed.distance(near);
    let far_gap = find(far)?.distance(far);
    if distance >= 1e-6 || far_gap <= 1. {
        return Err(format!("unexpected native branch: near gap {distance}, far gap {far_gap}").into());
    }
    println!("short-arc\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{far_gap:.17e}",
        placed.x, placed.y, placed.z, far.x, far.y, far.z);
    Ok(())
}
