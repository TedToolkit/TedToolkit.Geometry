use solidcore_record::step::model::Curve2d;

pub(super) fn run() {
    let template = include_str!("../../Step/step_file_units_curves.stp");
    let primary = "GLOBAL_UNIT_ASSIGNED_CONTEXT((#112,#115))GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#116))";
    let secondary = "GLOBAL_UNIT_ASSIGNED_CONTEXT((#110,#111))";
    for (key, first, last) in [("multiple", primary, secondary), ("single", primary, primary), ("none", "", "")] {
        let input = template.replace("/*PRIMARY_CONTEXT*/", first).replace("/*SECONDARY_CONTEXT*/", last);
        let model = step_export::import(input.as_bytes(), &step_export::Limits::default()).unwrap();
        let units = model.bodies.iter().flat_map(|body| [body.step_id as f64, body.unit_mm, body.uncertainty_mm.unwrap_or(0.)]);
        emit(&format!("units-{key}"), units);
        emit(&format!("skipped-{key}"), model.skipped.iter().map(|body| body.step_id as f64));
        let mut diagnostics = vec![
            f64::from(model.diagnostics.iter().any(|d| d.message.contains("no GLOBAL_UNIT_ASSIGNED_CONTEXT"))),
            f64::from(model.diagnostics.iter().any(|d| d.message.contains("distinct unit contexts"))),
        ];
        diagnostics.extend(model.diagnostics.iter().filter(|d| d.message.contains("no representation context"))
            .filter_map(|d| d.step_id).map(|id| id as f64));
        emit(&format!("unit-diagnostics-{key}"), diagnostics);

        let index = &model.file_pcurves;
        emit(&format!("pcurve-diagnostics-{key}"), index.diagnostics.iter().filter_map(|d| d.step_id).map(|id| id as f64));
        emit(&format!("face-charts-{key}"), index.face_surfaces.iter().flat_map(|(&face, &surface)| [face as f64, surface as f64]));
        let mut values = Vec::new();
        for (&edge_id, curves) in &index.edges {
            values.extend([edge_id as f64, curves.len() as f64]);
            for curve in curves {
                values.push(curve.surface as f64);
                let uv = |u: f64, v: f64| [if curve.surface == 5 { u.to_radians() } else { u }, v];
                match &curve.curve {
                    Curve2d::Line { origin, dir } => {
                        values.push(0.);
                        values.extend(uv(origin[0], origin[1]));
                        values.extend(uv(dir[0], dir[1]));
                    }
                    Curve2d::Conic { centre, axis1, axis2 } => {
                        values.push(1.);
                        values.extend(uv(centre[0], centre[1]));
                        values.extend(uv(axis1[0], axis1[1]));
                        values.extend(uv(axis2[0], axis2[1]));
                    }
                    Curve2d::BSpline(spline) => {
                        values.extend([2., spline.degree as f64, spline.points.len() as f64, spline.knots.len() as f64]);
                        values.extend(spline.points.iter().flat_map(|p| uv(p[0], p[1])));
                        values.extend(&spline.knots);
                        values.extend(spline.mults.iter().map(|&k| k as f64));
                        values.extend(spline.weights.iter().flatten());
                    }
                }
                let trim_units = |t: f64| if matches!(curve.curve, Curve2d::Conic { .. }) { t.to_radians() } else { t };
                values.push(f64::from(curve.trim.is_some()));
                if let Some((first, last)) = curve.trim {
                    values.extend([trim_units(first), trim_units(last)]);
                }
            }
        }
        emit(&format!("pcurves-{key}"), values);
    }
}

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("file-{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
