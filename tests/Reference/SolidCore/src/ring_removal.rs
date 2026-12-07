// Replays the ring removals in fork_52bfef0_ring_fillet_removal.rs at the pinned revision.
use solidcore::{
    Brep, Kernel,
    blend::{
        fillet_executive::api::fillet_edges,
        fillet_removal::{delete_fillet_face, ring::RingFilletRemoval},
    },
    boolean::api_brep::{boolean_intersection, boolean_union},
    curve::curve::Curve,
    math::{Point3, Vec3},
    primitive::{api_curves::{create_ellipse, create_line_segment}, api_primitives::{create_box, create_cylinder, create_sphere, create_torus}},
    geom::{attribute::ObjectKey, object::ObjectRef},
    nurbs::b_spline_curve::p1::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType},
    sweep::api_brep::create_linear_sweep,
    topology::{brep::{p2::ArenaNotifyState, p3}, edge, vertex},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, radius, height, fillet_radius, diagonal) in [
        ("boss", 10., 10., 2., 75.),
        ("boss-copy", 10., 10., 2., 75.),
        ("sphere", 4., 6., 1., 15.),
        ("torus", 8., 0., 0.5, 24.),
        ("elliptic-boss", 4., 4., 0.6, 28.),
        ("inclined-elliptic-boss", 4., 4.8, 0.6, 28.),
        ("spline-boss", 4., 4., 0.6, 28.),
    ] {
        let mut kernel = Kernel::default();
        let model = name.strip_suffix("-copy").unwrap_or(name);
        let mut body = make_source(model, &mut kernel)?;
        let center = match model {
            "boss" => Point3::new(30., 20., height),
            "elliptic-boss" | "inclined-elliptic-boss" | "spline-boss" => Point3::new(10., 8., height),
            _ => Point3::new(0., 0., height),
        };
        let rim = find_rim(&body, center, radius)?;
        fillet_edges(&mut kernel, &mut body, &[rim], fillet_radius, 1, 1, 1.)?;
        if name != model {
            body = caller_named_copy(&mut kernel, &body)?;
        }
        let mut selected = None;
        for id in body.face_list().to_vec() {
            if RingFilletRemoval::is_ring(&kernel, &mut body, Some(id), 2.)? {
                if selected.replace(id).is_some() {
                    return Err("Ambiguous ring round".into());
                }
            }
        }
        let round = selected.ok_or("Missing ring round")?;
        if name == model && let Some(directory) = std::env::var_os("TEDTOOLKIT_RING_REMOVAL_SOURCE_DIRECTORY") {
            use solidcore_step::write::product::{ExportBody, Header, bodies};
            let file_name = format!("wr605-{name}-source.stp");
            let path = std::path::PathBuf::from(directory).join(&file_name);
            let (record, _) = solidcore_convert::brep::to_record(&mut kernel, &mut body)?;
            let header = Header { file_name, ..Header::default() };
            let part = ExportBody { name: name.into(), record: &record, color: None, faces: vec![] };
            std::fs::write(path, bodies(vec![part], &header)?)?;
        }
        super::variable_edge_junctions::write_measured_round(&format!("{name}-source"), &mut kernel, &mut body, diagonal)?;
        body.set_editing_enabled(true);
        delete_fillet_face(&mut kernel, &mut body, round, None)?;
        body.refresh_cached_topology();
        find_rim(&body, center, radius)?;
        super::variable_edge_junctions::write_measured_round(name, &mut kernel, &mut body, diagonal)?;
    }
    Ok(())
}

fn caller_named_copy(kernel: &mut Kernel, body: &Brep) -> Result<Brep, Box<dyn Error>> {
    let name = |entity, domain: u64| {
        let reference = p3::topology_ref(0, entity);
        ObjectRef {
            type_code: reference.type_code,
            key: ObjectKey(domain + reference.type_code as u64 * 1_000_000 + (reference.key.0 & 0xffff_ffff)),
        }
    };
    let target = |entity| name(entity, 100_000_000);
    let mut state = ArenaNotifyState::new(&Brep::new());
    let mut environment = state.env(None);
    environment.key_of = &target;
    Ok(p3::api_brep_copy(kernel, &mut environment, Some(body), &|entity| name(entity, 0))?)
}

fn make_source(name: &str, kernel: &mut Kernel) -> Result<Brep, Box<dyn Error>> {
    Ok(match name {
        "boss" => {
            let plate = create_box(kernel, Point3::ZERO, 60., 40., 10.)?;
            let boss = create_cylinder(kernel, Vec3::new(30., 20., 10.), 10., 10.)?;
            boolean_union(kernel, plate, boss)?
        }
        "sphere" => {
            let stem = create_cylinder(kernel, Vec3::ZERO, 4., 6.)?;
            let ball = create_sphere(kernel, Point3::new(0., 0., 3.), 5.)?;
            let clip = create_box(kernel, Point3::new(-6., -6., 6.), 12., 12., 3.)?;
            let cap = boolean_intersection(kernel, ball, clip)?;
            boolean_union(kernel, stem, cap)?
        }
        "torus" => {
            let torus = create_torus(kernel, Point3::ZERO, 6., 2.)?;
            let clip = create_box(kernel, Point3::new(-9., -9., 0.), 18., 18., 3.)?;
            boolean_intersection(kernel, torus, clip)?
        }
        "elliptic-boss" | "inclined-elliptic-boss" | "spline-boss" => {
            let inclined = name == "inclined-elliptic-boss";
            let plate = if inclined {
                let corners = [Point3::new(0., 0., -2.), Point3::new(20., 0., 2.),
                    Point3::new(20., 16., 2.), Point3::new(0., 16., -2.)];
                let mut profile = Vec::new();
                for i in 0..corners.len() {
                    profile.push(Curve::from(create_line_segment(corners[i], corners[(i + 1) % corners.len()])?));
                }
                let chain: Vec<_> = profile.iter().map(Some).collect();
                create_linear_sweep(kernel, &chain, Vec3::new(0., 0., 1.), 4., true)?
            } else {
                create_box(kernel, Point3::ZERO, 20., 16., 4.)?
            };
            let z = if inclined { 3. } else { 4. };
            let profile = if name == "spline-boss" {
                let controls = [(4., 0.), (4., 1.2), (2.4, 2.), (0., 2.), (-2.4, 2.), (-4., 1.2), (-4., 0.),
                    (-4., -1.2), (-2.4, -2.), (0., -2.), (2.4, -2.), (4., -1.2), (4., 0.)]
                    .map(|(x, y)| Point3::new(10. + x, 8. + y, z));
                Curve::from(BSplineCurve::create_canonical(&CanonicalData {
                    dim: 3, degree: 3, control_points: &controls, form: BSplineCurveForm::Unspecified,
                    knot_multiplicities: &[4, 3, 3, 3, 4], knots: &[0., 0.25, 0.5, 0.75, 1.],
                    knot_type: KnotType::Unspecified, weights: None, trim: None,
                })?)
            } else {
                Curve::from(create_ellipse(kernel, Point3::new(10., 8., z), 4., 2.)?)
            };
            let boss = create_linear_sweep(kernel, &[Some(&profile)], Vec3::new(0., 0., 1.), 9. - z, true)?;
            boolean_union(kernel, plate, boss)?
        }
        _ => return Err("Unknown ring source".into()),
    })
}

fn find_rim(body: &Brep, center: Point3, radius: f64) -> Result<solidcore::topology::EdgeId, Box<dyn Error>> {
    for id in body.edges().ids() {
        if edge::is_closed(body, id)? && let Some(start) = edge::start_vertex(body, id)? {
            let p = vertex::point(body, start)?;
            if (p.z - center.z).abs() < 1e-7 && ((p.x - center.x).hypot(p.y - center.y) - radius).abs() < 1e-7 {
                return Ok(id);
            }
        }
    }
    Err("Missing circular rim".into())
}
