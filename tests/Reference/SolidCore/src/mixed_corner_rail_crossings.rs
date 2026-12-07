use solidcore::{
    Brep, EdgeId, Kernel, Point3, blend::fillet_executive::session::FilletSession,
    blend::fillet_solver::p1::FilletSurfaceGeneratorType,
    boolean::api_brep::{boolean_difference, boolean_intersection}, kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_cylinder},
    query::api_queries::edge_closest_point, surface::surface::SurfaceKind,
    topology::{brep::p5::remove_faces, face::p4 as face_topology, vertex},
};
use solidcore_convert::brep::to_record;
use solidcore_ops::Body;

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    sample(&[("radius-2", [2., 2.]), ("radius-5", [5., 5.])], false, false)
}

pub(super) fn run_rim() -> Result<(), Box<dyn std::error::Error>> {
    sample(&[("radius-2", [2., 2.]), ("radius-5", [5., 5.])], true, false)
}

pub(super) fn run_unequal() -> Result<(), Box<dyn std::error::Error>> {
    sample(&[("radius-2-5", [2., 5.]), ("radius-5-2", [5., 2.])], true, false)
}

pub(super) fn run_curved_cap() -> Result<(), Box<dyn std::error::Error>> {
    sample(&[("curved-cap", [2., 2.])], true, true)
}

fn sample(cases: &[(&str, [f64; 2])], shell: bool, curved_cap: bool)
    -> Result<(), Box<dyn std::error::Error>>
{
    for &(name, radii) in cases {
        let mut k = Kernel::default();
        if curved_cap {
            k.fixes = UpstreamFixes::all();
        }
        let stock = create_box(&mut k, Point3::ZERO, 60., 40., 20.)?;
        let cut = create_box(&mut k, Point3::new(40., 20., 10.), 30., 30., 20.)?;
        let mut body = boolean_difference(&mut k, stock, cut)?;
        if curved_cap {
            let cap = create_cylinder(&mut k, Point3::new(30., 0., -1.), 45., 22.)?;
            body = boolean_intersection(&mut k, body, cap)?;
            let (record, _) = to_record(&mut k, &mut body).map_err(|e| format!("{e:?}"))?;
            println!("{name}-source\t{}", serde_json::to_string(&record)?);
        }
        let edges = [edge_at(&k, &body, Point3::new(50., 20., 10.))?,
            edge_at(&k, &body, Point3::new(60., 30., 10.))?];
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            if radii[0] == radii[1] {
                session.prepare_constant_radius_edges(&mut k, &edges, radii[0], 1, 1, 1.)?;
            } else {
                session.prepare_per_edge_constant_radius(&mut k, &edges, &radii,
                    &[FilletSurfaceGeneratorType::Circular; 2], 1, 1.)?;
            }
            session.do_fillet(&mut k)?;
        }
        // Read the corner produced by the actual native pipeline in fork_cae8618_l_box_corner_patch.
        let corner = Point3::new(60., 20., 10.);
        let mut patch = None;
        for face in body.faces().ids() {
            if !body.face(face)?.surface.as_ref().is_some_and(|s| matches!(s.kind(), SurfaceKind::BSpline(_))) {
                continue;
            }
            let vertices = face_topology::vertices(&body, face, None, false, None)?;
            let points = vertices.into_iter().map(|id| vertex::point(&body, id))
                .collect::<solidcore::Result<Vec<_>>>()?;
            if points.is_empty() || points.iter().any(|p| p.distance(corner) > 2. * radii[0].max(radii[1])) {
                continue;
            }
            if patch.replace((face, points)).is_some() { return Err("expected one corner patch".into()); }
        }
        let (patch, mut points) = patch.ok_or("missing corner patch")?;
        points.sort_by(|a, b| a.z.total_cmp(&b.z).then(a.y.total_cmp(&b.y)).then(a.x.total_cmp(&b.x)));
        print!("{name}\t{}", points.len());
        for point in points {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
        if shell {
            let volume = Body::from_kernel(body.clone_standing_for_self()?).volume(1e-8)?;
            print!("\t{volume:.17e}\t{}\t{}\t{}", body.faces().ids().count(),
                body.edges().ids().count(), body.vertices().ids().count());
        }
        println!();
        if shell {
            let editing = body.editing_enabled();
            body.set_editing_enabled(true);
            remove_faces(&mut k, &mut body, true, &[patch])?;
            body.set_editing_enabled(editing);
            let (record, _) = to_record(&mut k, &mut body).map_err(|e| format!("{e:?}"))?;
            println!("{name}-open\t{}", serde_json::to_string(&record)?);
        }
    }
    Ok(())
}

fn edge_at(k: &Kernel, body: &Brep, pick: Point3) -> Result<EdgeId, Box<dyn std::error::Error>> {
    for id in body.edges().ids() {
        if edge_closest_point(k, body, id, pick)?.closest.distance < 1e-7 {
            return Ok(id);
        }
    }
    Err(format!("missing edge at {pick:?}").into())
}
