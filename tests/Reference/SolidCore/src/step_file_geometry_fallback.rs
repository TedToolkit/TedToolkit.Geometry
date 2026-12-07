use solidcore_record::step::model::{Curve2d, Model};

pub(super) fn run() {
    let template = include_str!("../../Step/step_file_units_curves.stp")
        .replace("/*PRIMARY_CONTEXT*/", "GLOBAL_UNIT_ASSIGNED_CONTEXT((#112,#115))")
        .replace("/*SECONDARY_CONTEXT*/", "GLOBAL_UNIT_ASSIGNED_CONTEXT((#110,#111))");
    let addendum = include_str!("../../Step/step_file_geometry_fallback_addendum.txt");
    for case in ["shared", "recovered", "source-fallback"] {
        let (text, loose_face) = match case {
            "shared" => (template.replace("'Primary chart',(#41)", "'Primary chart',(#43)"), true),
            "recovered" => (template.replace("(#41));", "(#43));"), true),
            _ => (template.replace("(#41));", "(#99998));"), false),
        };
        let addendum = addendum.replace("/*LOOSE_FACE*/", if loose_face { "#39=ADVANCED_FACE('',(),#84,.T.);" } else { "" });
        let text = text.replace("ENDSEC;\nEND-ISO-10303-21;", &format!("{addendum}ENDSEC;\nEND-ISO-10303-21;"));
        let model = step_export::import(text.as_bytes(), &step_export::Limits::default()).unwrap();
        observe(case, &model);
    }
}

fn observe(case: &str, model: &Model) {
    emit(case, "bodies", model.bodies.iter().flat_map(|body| [body.step_id as f64, body.unit_mm]));
    emit(case, "failures", model.skipped.iter().map(|failure| failure.step_id as f64));
    let index = &model.file_pcurves;
    emit(case, "faces", index.face_surfaces.iter().flat_map(|(&face, &support)| [face as f64, support as f64]));
    emit(case, "edges", index.edges.iter().flat_map(|(&edge, curves)| [edge as f64, curves.len() as f64]));
    emit(case, "diagnostics", index.diagnostics.iter().filter_map(|diagnostic| diagnostic.step_id).map(|id| id as f64));
    let pcurve = &index.edges[&15][0];
    let Curve2d::Line { origin, dir } = pcurve.curve else { panic!("expected shared pcurve line") };
    emit(case, "shared-line", [origin[0].to_radians(), origin[1], dir[0].to_radians(), dir[1]]);
}

fn emit(case: &str, key: &str, values: impl IntoIterator<Item = f64>) {
    print!("mapping-{case}-{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
