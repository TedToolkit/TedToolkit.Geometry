use solidcore_step::{p21, topology::read_solids};

#[path = "step_file_topology.rs"]
mod topology;
#[path = "step_file_units_curves.rs"]
mod file_units_curves;
#[path = "step_file_mapped_geometry.rs"]
mod file_geometry;
#[path = "step_file_geometry_fallback.rs"]
mod geometry_fallback;

fn main() {
    run("");
}

pub fn run(record_prefix: &str) {
    let text = include_str!("../../Step/step_voids.stp").replace("One cavity", "").replace(
        "ENDSEC;\nEND-ISO-10303-21;",
        &format!("{}ENDSEC;\nEND-ISO-10303-21;", include_str!("../../Step/step_file_import_addendum.txt")),
    );
    let exchange = p21::parse(&text).unwrap();
    let imported = read_solids(&exchange);
    print!("bodies");
    for solid in &imported.solids {
        let brep = &solid.brep;
        let high_x = brep.vertices.iter().map(|v| v.point[0]).reduce(f64::max).unwrap_or(0.);
        let low_x = brep.vertices.iter().map(|v| v.point[0]).reduce(f64::min).unwrap_or(0.);
        print!("\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.17e}\t{}\t{low_x:.17e}\t{high_x:.17e}",
            solid.item, brep.vertices.len(), brep.edges.len(), brep.faces.len(), brep.shells.len(),
            brep.regions.len(), u8::from(solid.sheet), brep.tolerance,
            u8::from(solid.notes.iter().any(|note| note.contains("file states a tolerance"))));
    }
    println!();
    print!("failures");
    for item in &imported.failures {
        print!("\t{}", item.item);
    }
    println!();
    print!("face-origins");
    for id in imported.solids.iter().flat_map(|body| body.face_origin.iter()) {
        print!("\t{id}");
    }
    println!();
    let names: Vec<_> = imported.solids.iter().map(|body| (&body.name, &body.product)).collect();
    println!("{record_prefix}names\t{}", serde_json::to_string(&names).unwrap());
    topology::run(record_prefix);
    file_units_curves::run();
    file_geometry::run();
    geometry_fallback::run();
}
