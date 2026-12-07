use solidcore::{
    Kernel,
    mass::integrator::properties::{brep_area, brep_volume_default},
};
use solidcore_convert::brep::to_kernel_body;
use solidcore_ops::{make_cone, make_sphere, sweep::{Curve, revolve}};
use solidcore_record::brep::Brep;
use solidcore_step::{p21, topology::read_solid, units, write::{GeomWriter, Writer, topology}};
use std::{error::Error, f64::consts::{FRAC_PI_2, TAU}};

pub fn run() -> Result<(), Box<dyn Error>> {
    solidcore_ops::session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    let sphere = make_sphere([3., 4., 5.], 5.)?.to_record()?.0;
    let cone = make_cone([3., 4., 5.], 5., 0., 10.)?.to_record()?.0;
    let profile = [Curve::Arc { center: [5., 0., 0.], axis: [0., -1., 0.], reference: [1., 0., 0.],
        radius: 5., start: 0., end: TAU }];
    let horn = revolve(&profile, [0.; 3], [0., 0., 1.], FRAC_PI_2, true)?.to_record()?.0;
    let fixture = p21::parse(include_str!("../../Step/step_poles.stp"))?;
    let spline = read_solid(&fixture, 265, units::context(&fixture, 268))?.brep;
    observe("sphere", &sphere, "SPHERICAL_SURFACE")?;
    observe("cone", &cone, "CONICAL_SURFACE")?;
    observe("spline-pole", &spline, "B_SPLINE_SURFACE_WITH_KNOTS")?;
    observe("horn-sector", &horn, "BOUNDED_SURFACE")?;
    Ok(())
}

fn observe(key: &str, record: &Brep, support_name: &str) -> Result<(), Box<dyn Error>> {
    let mut writer = Writer::new();
    let written = topology::brep(&mut GeomWriter::new(&mut writer), record, key)?;
    let exchange = p21::parse(&writer.file("singular-faces.stp", "AUTOMOTIVE_DESIGN"))?;
    let referenced = |parameter: &p21::Param| -> Result<_, Box<dyn Error>> {
        let id = parameter.as_ref_id().ok_or("Expected an entity reference")?;
        exchange.entities.get(&id).ok_or_else(|| "Unknown entity reference".into())
    };
    let faces: Vec<_> = exchange.entities.values().filter(|entity| entity.name() == "ADVANCED_FACE").collect();
    let face = faces.iter().copied().find(|face| {
        referenced(&face.params()[2]).is_ok_and(|support| support.records.iter().any(|item| item.name == support_name))
    }).ok_or_else(|| format!("{key}: missing {support_name}"))?;
    let support_id = face.params()[2].as_ref_id().ok_or("Missing face support")?;
    let bounds = face.params()[1].as_list().ok_or("Missing face bounds")?;
    let mut uses = 0;
    for bound in bounds {
        let loop_item = referenced(&referenced(bound)?.params()[1])?;
        if loop_item.name() == "EDGE_LOOP" {
            uses += loop_item.params()[1].as_list().ok_or("Missing loop edges")?.len();
        }
    }
    let count = |name| exchange.entities.values().filter(|entity| entity.name() == name).count();
    let pcurves = exchange.entities.values().filter(|entity| entity.name() == "PCURVE" &&
        entity.params()[1].as_ref_id() == Some(support_id)).count();
    let sense = face.params()[3].as_bool().ok_or("Missing face sense")?;

    let (area, volume) = measure(key, record)?;
    let solid = *written.solids.first().ok_or("Missing written solid")?;
    let restored = read_solid(&exchange, solid, units::Context::default())?.brep;
    let (reopened_area, reopened_volume) = measure(key, &restored)?;
    println!("{key}\t{}\t{}\t{}\t{}\t{}\t{uses}\t{pcurves}\t{}\t{area:.17e}\t{volume:.17e}\t{reopened_area:.17e}\t{reopened_volume:.17e}",
        written.solids.len(), count("ADVANCED_FACE"), count("VERTEX_POINT"), count("EDGE_CURVE"), count("VERTEX_LOOP"),
        u8::from(sense));
    Ok(())
}

fn measure(key: &str, record: &Brep) -> Result<(f64, f64), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let mut body = to_kernel_body(&mut kernel, record, true)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|e| format!("{key} area: {e:?}"))?;
    let volume = brep_volume_default(&kernel, &mut body, 1e-7).map_err(|e| format!("{key} volume: {e:?}"))?;
    Ok((area, volume))
}
