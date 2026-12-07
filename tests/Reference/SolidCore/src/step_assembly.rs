use solidcore_record::brep::Brep;
use solidcore_step::{p21, read::{Reader, Units}, topology::read_solid, units, write::product::{self, ExportError, ExportProduct, Header}};
use std::error::Error;

const IDENTITY: [[f64; 4]; 4] = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]];
const TURN: [[f64; 4]; 4] = [[0., 1., 0., 0.], [-1., 0., 0., 0.], [0., 0., 1., 0.], [50., -3., 7., 1.]];

pub fn run() -> Result<(), Box<dyn Error>> {
    let fixture = p21::parse(include_str!("../../Step/step_voids.stp"))?;
    let box_record = read_solid(&fixture, 10, units::Context::default())?.brep;
    let assembly = vec![
        leaf("Unreachable", &box_record),
        leaf(" ", &box_record),
        node("Mount", vec![(1, displaced(2., 0., 0.), "Seat".into())]),
        node("Root", vec![(2, TURN, "Left".into()), (2, displaced(-5., 3., 0.), "Right".into()),
            (1, displaced(-3., 4., 1.), String::new())]),
        node("Unreachable cycle", vec![(4, IDENTITY, String::new())]),
    ];
    let written = product::products_with_face_ids(&assembly, 3, &Header::default())?;
    let exchange = p21::parse(&written.text)?;
    let product_count = exchange.entities.values().filter(|entity| entity.name() == "PRODUCT").count();
    let solid_count = exchange.entities.values().filter(|entity| entity.name() == "MANIFOLD_SOLID_BREP").count();
    print!("assembly-products\t{product_count}\t{solid_count}");
    for body_maps in &written.face_ids {
        print!("\t{}\t{}", body_maps.len(), body_maps.iter().map(Vec::len).sum::<usize>());
    }
    println!();

    let reader = Reader::new(&exchange, Units::default());
    let mut rows = Vec::new();
    for entity in exchange.entities.values().filter(|entity| entity.name() == "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
        let relationship = referenced(&exchange, &entity.params()[0])?;
        let shape = referenced(&exchange, &entity.params()[1])?;
        let usage = referenced(&exchange, &shape.params()[2])?;
        let parent = definition_name(&exchange, &usage.params()[3])?;
        let child = definition_name(&exchange, &usage.params()[4])?;
        let names = ["Part", "Mount", "Root"];
        let occurrences = ["Seat", "Left", "Right", "Part:3"];
        let code = |name| names.iter().position(|entry| *entry == name).map(|i| i as f64).ok_or("Wrong product name");
        let name = usage.params()[0].as_str().ok_or("Unnamed occurrence")?;
        let slot = occurrences.iter().position(|entry| *entry == name).ok_or("Wrong occurrence name")?;
        let relation = relationship.records.iter().find(|record| record.name == "REPRESENTATION_RELATIONSHIP").ok_or("Missing relationship")?;
        let child_rep = referenced(&exchange, &relation.params[2])?;
        let parent_rep = referenced(&exchange, &relation.params[3])?;
        if child_rep.params()[0].as_str() != Some(child) || parent_rep.params()[0].as_str() != Some(parent) {
            return Err("Inconsistent shape representation direction".into());
        }
        let relation_transform = relationship.records.iter().find(|record| record.name == "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
            .ok_or("Missing transform relationship")?;
        let transform = referenced(&exchange, &relation_transform.params[0])?;
        let target = transform.params()[3].as_ref_id().ok_or("Missing target placement")?;
        let frame = reader.placement(target)?;
        rows.extend([code(parent)?, code(child)?, slot as f64]);
        rows.extend(frame.origin);
        rows.extend(frame.ref_direction);
        rows.extend(frame.y());
        rows.extend(frame.axis);
    }
    emit("assembly-occurrences", rows);

    let header = Header::default();
    let chain = product::products(&shared_chain(&box_record, 65), 0, &header)?;
    let accepted_occurrences = chain.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count() as f64;
    let too_long = product::products(&shared_chain(&box_record, 66), 0, &header) == Err(ExportError::Recursive);
    let deep_ok = product::products(&shared_at_depth(&box_record, 34), 0, &header).is_ok();
    let deep_refused = product::products(&shared_at_depth(&box_record, 35), 0, &header) == Err(ExportError::Recursive);
    let mut cycle = shared_at_depth(&box_record, 3);
    cycle[30].children.push((31, IDENTITY, String::new()));
    let cycle_refused = product::products(&cycle, 0, &header) == Err(ExportError::Recursive);
    emit("assembly-depth", [accepted_occurrences, f64::from(too_long), f64::from(deep_ok), f64::from(deep_refused), f64::from(cycle_refused)]);

    let mut malformed = Vec::new();
    for z in [[100., 0., 1., 0.], [0., 0., 2., 0.], [0., 1e-3, 1., 0.], [0., 0., -1., 0.]] {
        let mut matrix = IDENTITY;
        matrix[2] = z;
        malformed.push(matrix);
    }
    for (column, coefficient) in [(3, 2.), (3, 0.), (0, 0.5), (1, -1e-3), (2, 1.)] {
        let mut matrix = IDENTITY;
        matrix[column][3] = coefficient;
        malformed.push(matrix);
    }
    malformed.push(displaced(f64::NAN, 0., 0.));
    emit("assembly-invalid-placements", malformed.into_iter().map(|matrix| {
        let graph = [node("Root", vec![(1, matrix, String::new())]), leaf("Part", &box_record)];
        f64::from(product::products(&graph, 0, &header) == Err(ExportError::NotRigid))
    }));
    let stray = [node("Root", vec![]), leaf("Stray", &box_record)];
    let bad_reference = [node("Unreachable", vec![(99, IDENTITY, String::new())]), leaf("Root", &box_record)];
    emit("assembly-invalid-roots", [f64::from(product::products(&stray, 0, &header) == Err(ExportError::Nothing)),
        f64::from(product::products(&stray, 12, &header) == Err(ExportError::Nothing)),
        f64::from(product::products(&bad_reference, 1, &header) == Err(ExportError::BadReference))]);
    Ok(())
}

fn referenced<'a>(exchange: &'a p21::Exchange, parameter: &p21::Param) -> Result<&'a p21::Entity, Box<dyn Error>> {
    Ok(exchange.get(parameter.as_ref_id().ok_or("Expected a STEP reference")?).ok_or("Missing referenced entity")?)
}

fn definition_name<'a>(exchange: &'a p21::Exchange, parameter: &p21::Param) -> Result<&'a str, Box<dyn Error>> {
    let definition = referenced(exchange, parameter)?;
    let formation = referenced(exchange, &definition.params()[2])?;
    let product = referenced(exchange, &formation.params()[2])?;
    Ok(product.params()[0].as_str().ok_or("Missing product name")?)
}

fn displaced(x: f64, y: f64, z: f64) -> [[f64; 4]; 4] {
    let mut matrix = IDENTITY;
    matrix[3] = [x, y, z, 1.];
    matrix
}

fn leaf<'a>(name: &str, record: &'a Brep) -> ExportProduct<'a> {
    ExportProduct { name: name.into(), bodies: vec![product::ExportBody { name: "Box".into(), record, color: None, faces: vec![] }], children: vec![] }
}

fn node<'a>(name: &str, children: Vec<(usize, [[f64; 4]; 4], String)>) -> ExportProduct<'a> {
    ExportProduct { name: name.into(), bodies: vec![], children }
}

fn shared_chain(record: &Brep, levels: usize) -> Vec<ExportProduct<'_>> {
    (0..levels).map(|index| if index + 1 == levels { leaf("Box", record) }
        else { node("Link", vec![(index + 1, IDENTITY, String::new()); 2]) }).collect()
}

fn shared_at_depth(record: &Brep, additional: usize) -> Vec<ExportProduct<'_>> {
    let mut result = vec![node("Root", vec![(1, IDENTITY, String::new()), (31, IDENTITY, String::new())])];
    for index in 1..30 {
        result.push(node("Common", vec![(index + 1, IDENTITY, String::new())]));
    }
    result.push(leaf("Box", record));
    for index in 0..additional {
        let next = if index + 1 == additional { 1 } else { index + 32 };
        result.push(node("Longer", vec![(next, IDENTITY, String::new())]));
    }
    result
}

fn emit(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
