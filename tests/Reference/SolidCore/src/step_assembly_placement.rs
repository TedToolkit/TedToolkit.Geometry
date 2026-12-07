use solidcore_ops::step_assembly::placed_bodies;
use solidcore_record::step::{p21, product};

const FIXTURE: &str = include_str!("../../Step/step_assembly.stp");

fn main() {
    let structure = product::read(&p21::parse(FIXTURE).unwrap()).unwrap();
    print!("structure");
    for count in [
        structure.definitions.len(), structure.representations.len(), structure.maps.len(),
        structure.links.len(), structure.occurrences.len(),
    ] {
        print!("\t{count}");
    }
    for &root in &structure.roots {
        print!("\t{}", structure.definitions[root].entity);
    }
    println!();
    print!("instances");
    for instance in structure.instances().unwrap() {
        let occurrence = instance.occurrence.map_or(-1, |i| structure.occurrences[i].entity as i64);
        let parent = instance.parent.map_or(-1, |i| i as i64);
        print!("\t{}\t{occurrence}\t{parent}", structure.definitions[instance.definition].entity);
    }
    println!();
    print!("placements");
    for body in placed_bodies(&structure).unwrap() {
        print!("\t{}", body.entity);
        for value in body.transform.into_iter().flatten() {
            print!("\t{value:.17e}");
        }
    }
    println!();

    let mut refusals = Vec::new();
    for (old, new) in [
        ("#22,#32,$", "#22,#12,$"),
        ("#160=REPRESENTATION_MAP(#74,#130)", "#160=REPRESENTATION_MAP(#74,#110)"),
        ("#115=MAPPED_ITEM('tilted',#160,#95)", "#115=MAPPED_ITEM('tilted',#160,#999)"),
    ] {
        let changed = FIXTURE.replace(old, new);
        assert_ne!(changed, FIXTURE);
        refusals.push(product::read(&p21::parse(&changed).unwrap()).is_err());
    }
    let singular = FIXTURE.replace("#160=REPRESENTATION_MAP(#74,#130)", "#160=REPRESENTATION_MAP(#96,#130)")
        .replace("#97=CARTESIAN", "#96=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#90,#90,#60,1.,$);\n#97=CARTESIAN");
    refusals.push(placed_bodies(&product::read(&p21::parse(&singular).unwrap()).unwrap()).is_err());
    print!("refusals");
    for refused in refusals {
        print!("\t{}", u8::from(refused));
    }
    println!();
}
