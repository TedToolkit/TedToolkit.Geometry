use solidcore::{
    Kernel,
    geom::{extent2d::Extent2d, vector3d::{Point3, Vec3}},
    surface::{cone::p1::Cone, sphere::{Sphere, SphereOptions}, surface::Surface, torus::{Torus, TorusOptions}},
    topology::{brep::{p2::edgeuses, sheet::sheet_on}, edgeuse::p3::get_or_create_uv_trim_curve},
};
use solidcore_convert::brep::to_record;
use solidcore_record::brep::Brep;
use solidcore_step::{p21, write::{GeomWriter, Writer, topology}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let mut kernel = Kernel::default();
    let origin = Point3::new(3., -1., 2.);
    let (x, y) = (Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.));
    for (kind, entity_name) in [("cylinder", "CYLINDRICAL_SURFACE"), ("cone", "CONICAL_SURFACE"),
        ("sphere", "SPHERICAL_SURFACE"), ("torus", "TOROIDAL_SURFACE")] {
        let mut original_sense = false;
        for (slot, (swap_uv, inside_out)) in [(false, false), (true, false), (false, true), (true, true)].into_iter().enumerate() {
            let surface = match kind {
                "cylinder" => Surface::from(Cone::new_cylinder_bounded(origin, x, y, 3., 0., 270., 4., swap_uv, inside_out, true)),
                "cone" => Surface::from(Cone::new_bounded(origin, x, y, 3., 1., 0., 270., 4., swap_uv, inside_out, true)),
                "sphere" => Surface::from(Sphere::new(&kernel, origin, x, y, Extent2d::from_bounds(0., -60., 270., 60.),
                    2., SphereOptions { swap_uv, inside_out, circle_nurb: None })?),
                _ => Surface::from(Torus::new(&kernel, origin, x, y, Extent2d::from_bounds(0., 0., 270., 270.),
                    5., 1.5, TorusOptions { swap_uv, inside_out, circle_nurb: None })?),
            };
            let (mut body, _) = sheet_on(&mut kernel, surface, 1e-6)?;
            for edgeuse in edgeuses(&body, None)? {
                get_or_create_uv_trim_curve(&kernel, &mut body, edgeuse, false, false, true)?.status?;
            }
            let (mut record, _) = to_record(&mut kernel, &mut body)?;
            let (analytic, pcurves, edges, sense) = inspect(&record, entity_name)?;
            if slot == 0 {
                original_sense = sense;
            }
            println!("{kind}-{slot}\t{}\t{pcurves}\t{edges}\t{}", u8::from(analytic),
                u8::from(sense != original_sense));
            if slot == 0 {
                let face = record.faces.first_mut().ok_or("Missing sheet face")?;
                face.surface = face.nurbs.take().ok_or("Missing authored form")?;
                let (analytic, pcurves, edges, sense) = inspect(&record, entity_name)?;
                println!("{kind}-derived\t{}\t{pcurves}\t{edges}\t{}", u8::from(analytic),
                    u8::from(sense != original_sense));
            }
        }
    }
    Ok(())
}

fn inspect(record: &Brep, entity_name: &str) -> Result<(bool, usize, usize, bool), Box<dyn Error>> {
    let mut writer = Writer::new();
    topology::brep(&mut GeomWriter::new(&mut writer), record, entity_name)?;
    let exchange = p21::parse(&writer.file("analytic-faces.stp", "AUTOMOTIVE_DESIGN"))?;
    let face = exchange.entities.values().find(|entity| entity.name() == "ADVANCED_FACE").ok_or("Missing face")?;
    let support = exchange.entities.get(&face.params()[2].as_ref_id().ok_or("Missing support")?).ok_or("Unknown support")?;
    let sense = face.params()[3].as_bool().ok_or("Missing same_sense")?;
    let pcurves = exchange.entities.values().filter(|entity| entity.name() == "PCURVE").count();
    let edges = exchange.entities.values().filter(|entity| entity.name() == "EDGE_CURVE").count();
    Ok((support.name() == entity_name, pcurves, edges, sense))
}
