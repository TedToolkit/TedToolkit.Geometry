use solidcore::{
    Brep, Kernel, Point3, boolean::api_brep::boolean_difference, kernel::UpstreamFixes,
    geom::certified::Verdict,
    primitive::api_primitives::{create_box, create_cylinder},
    query::contact::{Contact, boundary_distance, meets},
};
use solidcore_convert::brep::{to_kernel_body, to_record};
use std::error::Error;

fn row(contact: Contact) -> Vec<f64> {
    let finite = contact.upper.is_finite();
    vec![
        match contact.verdict {
            Verdict::No => 0.0,
            Verdict::Yes => 1.0,
            Verdict::Undecided => 2.0,
        },
        contact.lower,
        f64::from(finite),
        if finite { contact.upper } else { 0.0 },
        f64::from(contact.witness.is_some()),
    ]
}

fn main() -> Result<(), Box<dyn Error>> {
    let k = &mut Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let blank = create_box(k, Point3::ZERO, 4., 4., 1.)?;
    let tool = create_cylinder(k, Point3::new(2., 2., -1.), 1., 3.)?;
    let mut plate = boolean_difference(k, blank, tool)?;
    let mut peg = create_cylinder(k, Point3::new(2., 2., -2.), 0.75, 5.)?;
    meets(k, &mut plate, &mut peg, 0.1)?;
    let plate = to_record(k, &mut plate)?.0;
    let peg = to_record(k, &mut peg)?.0;

    let mut observations = serde_json::Map::new();
    for (name, first, second) in [("forward", &plate, &peg), ("reverse", &peg, &plate)] {
        let mut a: Brep = to_kernel_body(k, first, true)?;
        let mut b: Brep = to_kernel_body(k, second, true)?;
        let cold = boundary_distance(k, &mut a, &mut b, 1e-6)?;
        let contact = meets(k, &mut a, &mut b, 0.1)?;
        let warm = boundary_distance(k, &mut a, &mut b, 1e-6)?;
        observations.insert(format!("{name}-distance-cold"), serde_json::json!(row(cold)));
        observations.insert(format!("{name}-contact"), serde_json::json!(row(contact)));
        observations.insert(format!("{name}-distance-warm"), serde_json::json!(row(warm)));
    }
    println!("{}", serde_json::json!({ "observations": observations, "records": { "plate": plate, "peg": peg } }));
    Ok(())
}
