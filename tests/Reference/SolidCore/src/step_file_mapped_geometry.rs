use solidcore_record::step::model::{Curve, Frame, Surface};

pub(super) fn run() {
    let model = step_export::import(include_bytes!("../../Step/step_file_mapped_geometry.stp"), &step_export::Limits::default()).unwrap();
    emit("failures", &model.skipped.iter().map(|item| item.step_id as f64).collect::<Vec<_>>());
    emit("bodies", &model.bodies.iter().map(|body| body.step_id as f64).collect::<Vec<_>>());
    let body = model.bodies.iter().find(|body| body.step_id == 80).expect("valid file geometry body");
    let mut vertices = Vec::new();
    let mut edges = Vec::new();
    let mut polygons = Vec::new();
    let mut faces = Vec::new();
    for vertex in &body.vertices {
        vertices.push(vertex.step_id as f64);
        vertices.extend(vertex.point);
    }
    for edge in &body.edges {
        let start = body.vertices[edge.start].step_id as f64;
        let end = body.vertices[edge.end].step_id as f64;
        if edge.step_id == 0 {
            polygons.extend([start, end]);
            curve(&mut polygons, &edge.curve);
            continue;
        }
        let angle = |t: f64| match &edge.curve { Curve::Circle { .. } | Curve::Ellipse { .. } => t.to_radians(), _ => t };
        edges.extend([edge.step_id as f64, start, end, f64::from(edge.same_sense), angle(edge.t_start), angle(edge.t_end)]);
        curve(&mut edges, &edge.curve);
        if edge.step_id == 44 && let Curve::BSpline(spline) = &edge.curve {
            emit("rational-sample", &step_export::geom::bspline_point(spline, 0.37).unwrap());
        }
    }
    for face in &body.faces {
        faces.push(face.step_id as f64);
        match &face.surface {
            Surface::Plane { frame: f } => {
                faces.push(0.);
                frame(&mut faces, f);
            }
            Surface::Cylinder { frame: f, radius } => {
                faces.extend([1., *radius]);
                frame(&mut faces, f);
            }
            Surface::Cone { frame: f, radius, semi_angle_deg } => {
                faces.extend([2., *radius, semi_angle_deg.to_radians()]);
                frame(&mut faces, f);
            }
            Surface::Sphere { frame: f, radius } => {
                faces.extend([3., *radius]);
                frame(&mut faces, f);
            }
            Surface::Torus { frame: f, major, minor } => {
                faces.extend([4., *major, *minor]);
                frame(&mut faces, f);
            }
            Surface::Revolution { curve: basis, axis_origin, axis_dir } => {
                faces.push(5.);
                faces.extend(axis_origin);
                faces.extend(axis_dir);
                curve(&mut faces, basis);
            }
            Surface::Extrusion { curve: basis, dir, magnitude } => {
                faces.push(6.);
                faces.extend(dir.map(|v| v * magnitude));
                curve(&mut faces, basis);
            }
            Surface::BSpline(spline) => {
                faces.extend([7., spline.u_degree as f64, spline.v_degree as f64]);
                faces.extend(spline.points.iter().flatten().flatten());
                faces.extend(spline.weights.iter().flatten().flatten());
            }
        }
    }
    for (key, values) in [("vertices", vertices), ("edges", edges), ("polygon-edges", polygons), ("faces", faces)] {
        emit(key, &values);
    }
}

fn curve(values: &mut Vec<f64>, curve: &Curve) {
    match curve {
        Curve::Line { origin, dir, magnitude } => {
            values.push(0.);
            values.extend(origin);
            values.extend(dir.map(|v| v * magnitude));
        }
        Curve::Circle { frame: f, radius } => {
            values.extend([1., *radius]);
            frame(values, f);
        }
        Curve::Ellipse { frame: f, semi1, semi2 } => {
            values.extend([2., *semi1, *semi2]);
            frame(values, f);
        }
        Curve::BSpline(spline) => {
            let knots = step_export::geom::expand_knots(&spline.knots, &spline.mults, spline.points.len() + spline.degree as usize + 1).unwrap();
            values.extend([3., spline.degree as f64, spline.points.len() as f64, knots.len() as f64]);
            values.extend(spline.points.iter().flatten());
            values.extend(knots);
            values.extend(spline.weights.iter().flatten());
        }
    }
}

fn frame(values: &mut Vec<f64>, frame: &Frame) {
    values.extend(frame.origin);
    values.extend(frame.x);
    values.extend(frame.y);
}

fn emit(key: &str, values: &[f64]) {
    print!("spatial-{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
