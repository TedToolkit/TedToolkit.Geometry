use solidcore::{Kernel, mass::integrator::properties::{brep_area, brep_volume_default}};
use solidcore_convert::brep::to_kernel_body;
use solidcore_record::brep::{Brep, Region, Shell};
use solidcore_step::{p21, topology::{items, read_solid}, units, write::{GeomWriter, Writer, product, topology}};
use solidcore_tess::{MeshTolerance, plan};
use std::error::Error;

#[path = "step_brep_export_model.rs"]
mod export_model;
#[path = "step_faceted_writer.rs"]
mod faceted_writer;

pub fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(include_str!("../../Step/step_voids.stp"))?;
    for (key, id) in [("one", 50), ("two", 51)] {
        let solid = read_solid(&exchange, id, units::Context::default())?;
        let record = &solid.brep;
        let mut kernel = Kernel::new(&Default::default());
        let mut body = to_kernel_body(&mut kernel, record, true)?;
        let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Box area: {error:?}"))?;
        let volume = brep_volume_default(&kernel, &mut body, 1e-7).map_err(|error| format!("Box volume: {error:?}"))?;
        let voids = record.regions.iter().filter(|region| region.void).count();
        println!("{key}\t{}\t{}\t{}\t{}\t{}\t{voids}\t{area:.17e}\t{volume:.17e}",
            record.vertices.len(), record.edges.len(), record.faces.len(), record.shells.len(), record.regions.len());
        let (planned, stats) = plan(record, &MeshTolerance::chord(0.005), 20.0)?;
        let (mesh, refused) = planned.welded()?;
        if !stats.unmeshed.is_empty() || !refused.is_empty() {
            return Err(format!("Unmeshed {key} cavity solid: {:?}, {refused:?}", stats.unmeshed).into());
        }
        super::measure_mesh(&format!("{key}-mesh"), &mesh);
        observe_written(key, record)?;
    }
    let outer = read_solid(&exchange, 10, units::Context::default())?;
    observe_written("plain", &outer.brep)?;
    let faceted = p21::parse(include_str!("../../Step/step_faceted.stp"))?;
    let sheet = read_solid(&faceted, 89, units::Context::default())?;
    observe_written("hole", &sheet.brep)?;
    observe_part(&outer.brep, &sheet.brep)?;
    let vertex_loop = read_solid(&faceted, 140, units::Context::default())?;
    observe_written("vertex-loop", &vertex_loop.brep)?;
    let mut lower_dimensional = sheet.brep;
    lower_dimensional.faces.clear();
    lower_dimensional.regions = vec![Region { shells: vec![0], void: false }];
    lower_dimensional.shells = vec![Shell::Wire { edges: vec![0] }];
    let wire_refused = topology::layout(&lower_dimensional).is_err();
    lower_dimensional.edges.clear();
    lower_dimensional.shells = vec![Shell::Vertex { vertex: 0 }];
    let point_refused = topology::layout(&lower_dimensional).is_err();
    let mut interface = read_solid(&exchange, 50, units::Context::default())?.brep;
    interface.regions.iter_mut().find(|region| region.void).ok_or("Missing cavity region")?.void = false;
    let interface_refused = topology::layout(&interface).is_err();
    println!("layout-refusals\t{}\t{}\t{}", u8::from(wire_refused), u8::from(point_refused), u8::from(interface_refused));
    for (key, source) in [("mixed", 63), ("open", 64), ("closed", 65), ("incidence", 66)] {
        print!("model-{key}");
        for id in items(&exchange, source) {
            let record = read_solid(&exchange, id, units::Context::default())?.brep;
            let mut kernel = Kernel::new(&Default::default());
            let mut body = to_kernel_body(&mut kernel, &record, true)?;
            let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Model area: {error:?}"))?;
            let volume = brep_volume_default(&kernel, &mut body, 1e-7)
                .map_err(|error| format!("Model volume: {error:?}"))?;
            print!("\t{}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}",
                record.vertices.len(), record.edges.len(), record.faces.len(), record.shells.len(), record.regions.len());
        }
        println!();
    }
    export_model::run()?;
    faceted_writer::run()?;
    Ok(())
}

fn observe_part(box_record: &Brep, sheet_record: &Brep) -> Result<(), Box<dyn Error>> {
    let mut tight = box_record.clone();
    tight.tolerance = 0.01;
    let mut loose = tight.clone();
    loose.vertices[0].tolerance = 0.3;
    let mut sheet = sheet_record.clone();
    sheet.tolerance = 0.04;
    let empty = Brep { regions: vec![], shells: vec![], faces: vec![], edges: vec![], vertices: vec![], ..tight.clone() };
    let header = product::Header { file_name: "Gauge.STp".into(), author: "A'uthor".into(), ..Default::default() };
    let names = ["Tight", "Loose", "Twin", "Third", "Empty", "Sheet"];
    let written = product::bodies_with_face_ids(names.into_iter().zip([&tight, &loose, &tight, &tight, &empty, &sheet])
        .map(|(name, record)| part_body(name, record)).collect(), &header)?;
    let exchange = p21::parse(&written.text)?;
    let root = exchange.entities.values().find(|entity| entity.name() == "SHAPE_REPRESENTATION").ok_or("Missing shape representation")?;
    let context = units::context(&exchange, root.params()[2].as_ref_id().ok_or("Missing file context")?);
    let contexts = exchange.entities.values().filter(|entity| entity.records.iter()
        .any(|record| record.name == "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT")).count();
    println!("part-root\t{:.17e}\t{contexts}\t{}\t{}", context.uncertainty.ok_or("Missing file uncertainty")?,
        u8::from(root.params()[0].as_str() == Some("Gauge")), u8::from(written.text.contains("'A''uthor'")));
    print!("part-representations");
    for entity in exchange.entities.values() {
        let kind = match entity.name() {
            "ADVANCED_BREP_SHAPE_REPRESENTATION" => 1,
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION" => 2,
            _ => continue,
        };
        let context = units::context(&exchange, entity.params()[2].as_ref_id().ok_or("Missing body context")?);
        let names_in_run: Vec<_> = entity.params()[1].as_list().ok_or("Missing representation items")?.iter()
            .filter_map(|item| exchange.get(item.as_ref_id()?))
            .filter(|item| matches!(item.name(), "MANIFOLD_SOLID_BREP" | "SHELL_BASED_SURFACE_MODEL"))
            .map(|item| names.iter().position(|name| Some(*name) == item.params()[0].as_str()).ok_or("Unexpected item name"))
            .collect::<Result<_, _>>()?;
        print!("\t{kind}\t{:.17e}\t{}", context.uncertainty.ok_or("Missing body uncertainty")?, names_in_run.len());
        for index in names_in_run {
            print!("\t{index}");
        }
    }
    println!();
    print!("part-face-counts");
    for body in written.face_ids.first().ok_or("Missing face map")? {
        if body.iter().any(|id| exchange.get(*id).is_none_or(|entity| entity.name() != "ADVANCED_FACE")) {
            return Err("A mapped face is not an ADVANCED_FACE".into());
        }
        print!("\t{}", body.len());
    }
    println!();
    let empty_refused = product::bodies(vec![part_body("Empty", &empty)], &header).is_err();
    let mut invalid = tight;
    invalid.vertices[0].point[0] = f64::NAN;
    let invalid_refused = product::bodies(vec![part_body("Invalid", &invalid)], &header).is_err();
    println!("part-refusals\t{}\t{}", u8::from(empty_refused), u8::from(invalid_refused));
    Ok(())
}

fn part_body<'a>(name: &str, record: &'a Brep) -> product::ExportBody<'a> {
    product::ExportBody { name: name.into(), record, color: None, faces: vec![] }
}

pub(super) fn observe_written(key: &str, record: &Brep) -> Result<(), Box<dyn Error>> {
    let mut writer = Writer::new();
    let written = topology::brep(&mut GeomWriter::new(&mut writer), record, key)?;
    let exchange = p21::parse(&writer.file("topology.stp", "AUTOMOTIVE_DESIGN"))?;
    print!("written-{key}");
    for name in ["VERTEX_POINT", "EDGE_CURVE", "ORIENTED_EDGE", "FACE_OUTER_BOUND", "FACE_BOUND", "VERTEX_LOOP",
        "ADVANCED_FACE", "OPEN_SHELL", "CLOSED_SHELL", "ORIENTED_CLOSED_SHELL", "SURFACE_CURVE", "PCURVE"] {
        print!("\t{}", exchange.entities.values().filter(|entity| entity.name() == name).count());
    }
    let id = if let Some(sheet) = written.sheets {
        *items(&exchange, sheet).first().ok_or("No written sheet")?
    } else {
        *written.solids.first().ok_or("No written solid")?
    };
    let restored = read_solid(&exchange, id, units::Context::default())?.brep;
    let mut kernel = Kernel::new(&Default::default());
    let mut body = to_kernel_body(&mut kernel, &restored, true)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("Written area: {error:?}"))?;
    let volume = brep_volume_default(&kernel, &mut body, 1e-7).map_err(|error| format!("Written volume: {error:?}"))?;
    println!("\t{area:.17e}\t{volume:.17e}");
    Ok(())
}
