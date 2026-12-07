use solidcore_step::{p21, topology::{items, read_solid, roots}, units};

fn main() {
    let text = include_str!("../../Step/step_voids.stp").replace(
        "ENDSEC;\nEND-ISO-10303-21;",
        &format!("{}ENDSEC;\nEND-ISO-10303-21;", include_str!("../../Step/step_unlisted_addendum.txt")),
    );
    let exchange = p21::parse(&text).unwrap();
    let unlisted = roots(&exchange);
    assert!(unlisted.contains(&9006));
    print!("roots");
    for root in &unlisted {
        print!("\t{root}");
    }
    println!();
    print!("bodies");
    for root in unlisted.into_iter().filter(|root| matches!(*root, 63 | 9005 | 9006)) {
        for item in items(&exchange, root) {
            let record = read_solid(&exchange, item, units::Context::default()).unwrap().brep;
            print!("\t{root}\t{}\t{}\t{}\t{}", record.vertices.len(), record.edges.len(),
                record.faces.len(), record.shells.len());
        }
    }
    println!();
}
