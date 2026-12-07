use solidcore::Kernel;
use solidcore::mass::integrator::properties::{brep_area, brep_volume_default};
use solidcore_convert::brep::to_kernel_body;
use solidcore_record::brep::{Brep, Curve, Surface};
use solidcore_step::{p21, topology::read_solid, units};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

const CYLINDER: &str =
    include_str!("../../../../.reference/solidcore-legacy/crates/solidcore-step/tests/fixtures/closed-spline-cylinder.step");

pub fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(CYLINDER)?;
    let solid = read_solid(&exchange, 82, units::context(&exchange, 5))?;
    observe("closed-cylinder", &solid.brep)?;
    println!("closed-cylinder-circle-labels\t{}", solid.brep.edges.iter()
        .filter(|edge| matches!(edge.curve, Curve::Circle { .. })).count());

    let cones = p21::parse(include_str!("../../Step/step_flat_cones.stp"))?;
    let context = units::context(&cones, 70);
    for (key, id, z) in [("flat-cone", 47, 30.0), ("flat-cone-negative", 51, 30.0),
        ("flat-cone-limit", 55, 30.0), ("flat-cone-offset", 60, 30.0 - 1e-9)] {
        let solid = read_solid(&cones, id, context)?;
        if !solid.turned.is_empty() {
            return Err(format!("Unexpected turned faces for {key}: {:?}", solid.turned).into());
        }
        let Surface::Plane { origin, .. } = solid.brep.faces[5].parameters() else {
            return Err(format!("Expected a plane at the top of {key}").into());
        };
        if (origin[2] - z).abs() > 1e-12 {
            return Err(format!("Unexpected top height for {key}: {origin:?}").into());
        }
        println!("{key}-height\t{:.17e}", origin[2]);
        observe(key, &solid.brep)?;
    }
    println!("flat-cone-apex-rejected\t{}", u8::from(read_solid(&cones, 77, context).is_err()));
    println!("flat-cone-boundary-rejected\t{}", u8::from(read_solid(&cones, 67, context).is_err()));
    println!("flat-cone-right-angle-rejected\t{}", u8::from(read_solid(&cones, 73, context).is_err()));
    println!("flat-cone-angle-guard-rejected\t{}", u8::from(read_solid(&cones, 76, context).is_err()));

    let exchange = p21::parse(include_str!("../../Step/step_backtracking.stp"))?;
    let solid = read_solid(&exchange, 118, units::context(&exchange, 121))?;
    if !solid.notes.iter().any(|note| note.starts_with("1 control points of spline curves")) {
        return Err(format!("Expected one repaired edge control: {:?}", solid.notes).into());
    }
    solidcore_ops::record_check::validate(&solid.brep)?;
    solidcore_ops::record_check::agreement(&solid.brep)?;
    let points = solid.brep.edges.iter().find_map(|edge| match &edge.curve {
        Curve::Spline { points, .. } => Some(points),
        _ => None,
    }).ok_or("Missing repaired spline")?;
    print!("backtracking-controls");
    for [x, y, z] in points {
        print!("\t{x:.17e}\t{y:.17e}\t{z:.17e}");
    }
    println!();
    observe("backtracking", &solid.brep)?;

    let sheet = read_solid(&exchange, 158, units::context(&exchange, 121))?;
    if !sheet.notes.iter().any(|note| note.starts_with("1 control points of spline curves")) {
        return Err(format!("Expected one repaired surface control: {:?}", sheet.notes).into());
    }
    let Surface::Spline { points, .. } = sheet.brep.faces[0].parameters() else {
        return Err("Expected a polynomial spline support".into());
    };
    print!("backtracking-sheet-controls");
    for [x, y, z] in points.iter().flatten() {
        print!("\t{x:.17e}\t{y:.17e}\t{z:.17e}");
    }
    println!();
    observe("backtracking-sheet", &sheet.brep)?;

    let twins = p21::parse(include_str!("../../Step/step_twin_edges.stp"))?;
    let context = units::Context::default();
    let box_shape = read_solid(&twins, 239, context)?;
    if !box_shape.notes.iter().any(|note| note.contains("12 edges the file writes twice")) {
        return Err(format!("Expected twelve paired box edges: {:?}", box_shape.notes).into());
    }
    observe("twin-box", &box_shape.brep)?;
    for (key, id, merges) in [("twin-distinct", 240, None), ("twin-ambiguous", 243, Some("8 edges the file writes twice"))] {
        let sheet = read_solid(&twins, id, context)?;
        let note = sheet.notes.iter().find(|note| note.contains("edges the file writes twice"));
        if note.is_some() != merges.is_some() || merges.is_some_and(|prefix| !note.is_some_and(|n| n.contains(prefix))) {
            return Err(format!("Unexpected edge repair in {key}: {:?}", sheet.notes).into());
        }
        let record = &sheet.brep;
        println!("{key}\t{}\t{}\t{}\t{}\t{}", record.vertices.len(), record.edges.len(), record.faces.len(),
            record.shells.len(), record.regions.len());
    }

    let walls = p21::parse(include_str!("../../Step/step_folded_walls.stp"))?;
    let context = units::context(&walls, 200);
    for (name, id, count) in [("folded-wall", 168, 1), ("folded-wall-cap", 195, 2)] {
        let repaired = read_solid(&walls, id, context)?;
        if !repaired.notes.iter().any(|note| note.contains(&format!("{count} walls no wider than 0.01 mm left out"))) {
            return Err(format!("Expected folded wall removal for {name}: {:?}", repaired.notes).into());
        }
        observe(name, &repaired.brep)?;
    }
    for (name, id) in [("folded-wall-wide", 196), ("folded-wall-distinct", 197)] {
        let retained = read_solid(&walls, id, context)?;
        if retained.notes.iter().any(|note| note.contains("walls no wider")) {
            return Err(format!("Expected the wall to be retained in {name}: {:?}", retained.notes).into());
        }
        let record = &retained.brep;
        let mut kernel = Kernel::new(&Default::default());
        let mut body = to_kernel_body(&mut kernel, record, true)?;
        let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("{name} area: {error:?}"))?;
        println!("{name}\t{}\t{}\t{}\t{}\t{}\t{area:.17e}", record.vertices.len(), record.edges.len(),
            record.faces.len(), record.shells.len(), record.regions.len());
    }
    Ok(())
}

fn observe(key: &str, record: &Brep) -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::new(&Default::default());
    let mut body = to_kernel_body(&mut kernel, record, true)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("{key} area: {error:?}"))?;
    let volume = brep_volume_default(&kernel, &mut body, 1e-7)
        .map_err(|error| format!("{key} volume: {error:?}"))?;
    println!("{key}\t{}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
        record.vertices.len(), record.edges.len(), record.faces.len(), record.shells.len(), record.regions.len());
    let (planned, stats) = plan(record, &MeshTolerance::chord(0.005), 15.0)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed {key}: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh(&format!("{key}-mesh"), &mesh);
    Ok(())
}
