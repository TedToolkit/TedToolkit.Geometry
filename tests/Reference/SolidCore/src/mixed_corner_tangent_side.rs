use std::error::Error;

use solidcore::{
    Brep, EdgeId, Kernel, Point3,
    blend::fillet_executive::session::FilletSession,
    boolean::api_brep::boolean_union,
    kernel::UpstreamFixes,
    primitive::api_primitives::{create_box, create_cylinder},
    query::api_queries::edge_closest_point,
};
use solidcore_convert::brep::to_record;
use solidcore_ops::Body;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    // WR-597, with a straight convex edge and a circular concave edge at the tangent side.
    for (name, radius) in [("half", 0.5), ("one", 1.), ("two", 2.), ("four", 4.)] {
        let mut k = Kernel::default();
        k.fixes = UpstreamFixes::all();
        let stock = create_box(&mut k, Point3::new(0., -10., 0.), 40., 20., 15.)?;
        let peg = create_cylinder(&mut k, Point3::new(40., 0., 0.), 10., 30.)?;
        let mut body = boolean_union(&mut k, stock, peg)?;
        if name == "half" {
            emit("source", &mut k, &mut body)?;
        }
        let edges = [
            edge_at(&k, &body, Point3::new(20., -10., 15.))?,
            edge_at(&k, &body, Point3::new(30., 0., 15.))?,
        ];
        {
            let mut session = FilletSession::new(&mut k, &mut body)?;
            session.prepare_constant_radius_edges(&mut k, &edges, radius, 1, 1, 1.)?;
            session.do_fillet(&mut k)?;
        }
        let volume = Body::from_kernel(body.clone_standing_for_self()?).volume(1e-8)?;
        println!(
            "{name}\t{radius:.17e}\t{volume:.17e}\t{}\t{}\t{}",
            body.faces().ids().count(), body.edges().ids().count(), body.vertices().ids().count()
        );
        if matches!(name, "half" | "four") {
            emit(&format!("{name}-solid"), &mut k, &mut body)?;
        }
    }
    Ok(())
}

fn emit(name: &str, k: &mut Kernel, body: &mut Brep) -> Result<(), Box<dyn Error>> {
    let (record, _) = to_record(k, body).map_err(|e| format!("{e:?}"))?;
    println!("{name}\t{}", serde_json::to_string(&record)?);
    Ok(())
}

fn edge_at(k: &Kernel, body: &Brep, pick: Point3) -> Result<EdgeId, Box<dyn Error>> {
    for id in body.edges().ids() {
        if edge_closest_point(k, body, id, pick)?.closest.distance < 1e-7 {
            return Ok(id);
        }
    }
    Err(format!("missing edge at {pick:?}").into())
}
