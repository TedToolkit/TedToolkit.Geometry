use solidcore_record::step::{model::{Bound, Loop, OrientedEdge}, p21};
use std::error::Error;
use step_export::{map::{Limits, map_file}, validate::validate};

pub fn run() -> Result<(), Box<dyn Error>> {
    // The standalone faceted sheet from step-export's validate.rs regressions.
    let exchange = p21::parse(concat!(
        "ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;",
        "#6=FACE('',(#7));#7=FACE_OUTER_BOUND('',#8,.T.);#8=POLY_LOOP('',(#9,#10,#11));",
        "#9=CARTESIAN_POINT('',(0.,0.,0.));#10=CARTESIAN_POINT('',(3.,0.,0.));",
        "#11=CARTESIAN_POINT('',(0.,4.,0.));ENDSEC;END-ISO-10303-21;"
    ))?;
    let model = map_file(&exchange, &Limits::default());
    for name in ["sheet", "vertex-loop", "missing-face", "missing-loop-edge", "missing-loop-vertex", "missing-endpoint", "no-shells", "combined"] {
        let mut copy = model.clone();
        let body = copy.bodies.first_mut().ok_or("synthetic STEP sheet is missing")?;
        if matches!(name, "missing-face" | "combined") {
            body.shells[0].faces.push(99);
        }
        if matches!(name, "missing-loop-edge" | "combined") {
            body.faces[0].loops.push(Loop { outer: false, orientation: true,
                bound: Bound::Edges(vec![OrientedEdge { edge: 98, forward: true }]) });
        }
        if matches!(name, "vertex-loop" | "missing-loop-vertex" | "combined") {
            let vertex = if name == "vertex-loop" { 0 } else { 97 };
            body.faces[0].loops.push(Loop { outer: false, orientation: true, bound: Bound::Vertex(vertex) });
        }
        if matches!(name, "missing-endpoint" | "combined") {
            body.edges[0].start = 96;
            body.edges[0].end = 95;
        }
        if name == "no-shells" {
            body.shells.clear();
        }
        let body_id = body.step_id;
        let issues = validate(&exchange, &copy);
        print!("{name}\t{body_id}\t{}", issues.len());
        for issue in issues {
            if issue.step_id != Some(body_id) {
                return Err("mapped topology issue belongs to a different body".into());
            }
            let code = match issue.message.as_str() {
                "body has no shells" => 1,
                "shell references missing face 99" => 2,
                "face #6 references missing edge 98" => 3,
                "face #6 references missing vertex 97" => 4,
                "edge 0 references a missing vertex" => 5,
                other => return Err(format!("unexpected validation issue: {other}").into()),
            };
            print!("\t{code}");
        }
        println!();
    }
    Ok(())
}
