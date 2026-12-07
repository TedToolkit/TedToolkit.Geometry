use solidcore::eval::{Curve as EvalCurve, CurveEval};
use solidcore_ops::{Body, Error, body::{make_box, make_cylinder}, sweep::{Curve, drop_curves, face_section, loft_to_point, planar_faces, project_curves}};
use solidcore_record::brep::{Curve2, Loop, Surface};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let square = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]];
    let concave = [[1., 0., 0.], [7., 0., 0.], [7., 3., 0.], [4., 3., 0.], [4., 6., 0.], [1., 6., 0.]];
    let tilt = |[x, y, z]: [f64; 3]| [x + 6., y * 0.8 - z * 0.6 - 3., y * 0.6 + z * 0.8 + 9.];
    let mut reverse = square;
    reverse.reverse();
    for (name, section, apex) in [
        ("square", polygon(&square), [5., 5., 6.]),
        ("below-reversed", polygon(&reverse), [8., 1., -7.]),
        ("concave-tilted", polygon(&concave.map(tilt)), tilt([10., 8., 5.])),
    ] {
        emit_body(&format!("loft-apex-{name}"), loft_to_point(&section, apex)?)?;
    }
    let base = polygon(&square);
    let mut small_gap = base.clone();
    small_gap[0] = line(square[0], [square[1][0] - 3e-7, 0., 0.]);
    emit_body("loft-apex-small-gap", loft_to_point(&small_gap, [5., 5., 6.])?)?;
    let mut nonplanar = square;
    nonplanar[2][2] = 1.;
    print_row("loft-apex-refusals", [
        loft_to_point(&base[..3], [5., 5., 6.]),
        loft_to_point(&base, [5., 5., 0.]),
        loft_to_point(&base, [5., 5., 5e-9]),
        loft_to_point(&polygon(&nonplanar), [5., 5., 6.]),
        loft_to_point(&base, [1.1e9, 0., 6.]),
    ].map(|result| u8::from(result.is_err()) as f64));

    let box_body = make_box([0.; 3], [10.; 3])?;
    let (record, order) = box_body.to_record()?;
    let above = [line([2., 3., 20.], [8., 3., 20.])];
    let mut sections = vec![];
    let mut down = vec![];
    let mut up = vec![];
    for face in 0..record.faces.len() {
        sections.extend(read(face_section(&box_body, &order, face, [0., 0., 5.], [0., 0., 2.], 1e-6))?);
        down.extend(read(project_curves(&box_body, &order, face, &above, [0., 0., -3.], 1e-6))?);
        up.extend(read(project_curves(&box_body, &order, face, &above, [0., 0., 3.], 1e-6))?);
    }
    emit_curves("face-sweep-box-section", sections)?;
    emit_curves("face-sweep-box-project-down", down)?;
    emit_curves("face-sweep-box-project-up", up)?;
    print_row("face-sweep-refusals", [
        face_section(&box_body, &order, 6, [0.; 3], [0., 0., 2.], 1e-6),
        face_section(&box_body, &order, 0, [0.; 3], [0.; 3], 1e-6),
        project_curves(&box_body, &order, 6, &above, [0., 0., 2.], 1e-6),
        project_curves(&box_body, &order, 0, &above, [0.; 3], 1e-6),
        drop_curves(&box_body, &order, 6, &above, 1e-6),
        drop_curves(&box_body, &order, 0, &above, 1000.),
    ].map(|result| u8::from(matches!(result, Err(Error::Argument))) as f64));

    let mut loops = polygon(&[[0., 0., 0.], [6., 0., 0.], [6., 4., 0.], [0., 4., 0.]]);
    loops.extend(polygon(&[[2., 1., 0.], [2., 3., 0.], [4., 3., 0.], [4., 1., 0.]]));
    let (mut record, _) = planar_faces(&loops)?.to_record()?;
    assert_eq!(record.faces.len(), 1);
    // Match the authored UV rectangle in the managed sheet. A rotated chart's bounding box
    // contains extra points, which a normal drop retains even though the trim loops are the same.
    let face = &mut record.faces[0];
    face.surface = Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] };
    face.nurbs = None;
    face.domain = [[0., 6.], [0., 4.]];
    for ring in &mut face.loops {
        let Loop::Edges { edges } = ring else { return Err("expected a polygonal sheet".into()); };
        for trim in edges {
            let edge = &record.edges[trim.edge as usize];
            let [lo, hi] = edge.interval;
            let points = edge.vertices.map(|id| {
                let [x, y, _] = record.vertices[id as usize].point;
                [x, y]
            });
            trim.pcurve = Curve2::Spline { knots: vec![lo, lo, hi, hi], points: points.to_vec() };
        }
    }
    let (sheet, order) = Body::from_record(&record, false)?;
    let crossing = [line([-2., 2., 3.], [8., 2., 3.])];
    let above_hole = [line([2.25, 2., 3.], [3.75, 2., 3.])];
    emit_curves("face-sweep-hole-project", read(project_curves(&sheet, &order, 0, &crossing, [0., 0., -2.], 1e-6))?)?;
    emit_curves("face-sweep-hole-section", read(face_section(&sheet, &order, 0, [0., 2., 0.], [0., 3., 0.], 1e-6))?)?;
    emit_curves("face-sweep-hole-drop", read(drop_curves(&sheet, &order, 0, &crossing, 1e-6))?)?;
    emit_curves("face-sweep-inside-hole-project", read(project_curves(&sheet, &order, 0, &above_hole, [0., 0., -2.], 1e-6))?)?;
    emit_curves("face-sweep-inside-hole-drop", read(drop_curves(&sheet, &order, 0, &above_hole, 1e-6))?)?;

    let cylinder = make_cylinder([0.;3], 2., 6.)?;
    let (record, order) = cylinder.to_record()?;
    let face = record.faces.iter().position(|face| !matches!(face.surface, Surface::Plane { .. })).unwrap();
    let source = [line([0., 5., 1.], [0., 5., 4.])];
    emit_curves("face-sweep-cylinder-drop", read(drop_curves(&cylinder, &order, face, &source, 1e-6))?)?;
    Ok(())
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn polygon(corners: &[[f64; 3]]) -> Vec<Curve> {
    corners.iter().copied().enumerate().map(|(i, a)| line(a, corners[(i + 1) % corners.len()])).collect()
}

fn read(result: Result<Vec<(Curve, [f64; 2])>, Error>) -> Result<Vec<(Curve, [f64; 2])>, Error> {
    match result { Err(Error::Empty) => Ok(vec![]), result => result }
}

fn emit_curves(name: &str, curves: Vec<(Curve, [f64; 2])>) -> Result<(), Box<dyn std::error::Error>> {
    let mut row = vec![curves.len() as f64];
    for (curve, [lo, hi]) in curves {
        let Curve::Nurbs { points, knots, .. } = curve else { return Err("expected a portable NURBS".into()); };
        let homogeneous = points.iter().map(|p| [p[0] * p[3], p[1] * p[3], p[2] * p[3], p[3]]).collect();
        let evaluator = CurveEval::new(&EvalCurve::RationalSpline { knots, homogeneous })?;
        for u in [lo, 0.5 * (lo + hi), hi] {
            let p = evaluator.point(u).ok_or("could not evaluate the captured curve")?;
            row.extend([p.x, p.y, p.z]);
        }
    }
    print_row(name, row);
    Ok(())
}

fn emit_body(name: &str, body: Body) -> Result<(), Box<dyn std::error::Error>> {
    let (record, _) = body.to_record()?;
    let mut row = vec![record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
        body.volume(1e-9)?, body.area(1e-9)?];
    for vertex in record.vertices { row.extend(vertex.point); }
    print_row(name, row);
    Ok(())
}

pub(super) fn print_row(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for number in row { print!("\t{number:.17e}"); }
    println!();
}
