use solidcraft_sketch::{ConstraintKind, CurveKind, Sketch, point_along, solve};

type Point = (f64, f64, bool);

struct Case {
    name: &'static str,
    points: [Point; 4],
    rho: f64,
    fraction: Option<f64>,
    vertical_to: Option<usize>,
    edit_fraction: Option<f64>,
    target_apex: Option<(f64, f64)>,
}

const PARABOLA: Case = Case {
    name: "",
    points: [(-4.0, 0.0, true), (0.0, 8.0, true), (4.0, 0.0, true), (0.0, 6.0, false)],
    rho: 0.5,
    fraction: None,
    vertical_to: None,
    edit_fraction: None,
    target_apex: None,
};

const ASYMMETRIC: Case = Case {
    name: "",
    points: [(0.0, 0.0, true), (2.0, 5.0, true), (9.0, 1.0, true), (2.0, -3.0, false)],
    rho: 0.72,
    ..PARABOLA
};

const CASES: &[Case] = &[
    Case { name: "free-point-projects-to-the-interior", ..PARABOLA },
    Case {
        name: "incidence-coupled-to-a-vertical-alignment",
        rho: 0.27,
        vertical_to: Some(1),
        ..ASYMMETRIC
    },
    Case {
        name: "incidence-at-the-bounded-start",
        points: [PARABOLA.points[0], PARABOLA.points[1], PARABOLA.points[2], (-6.0, -2.0, false)],
        ..PARABOLA
    },
    Case {
        name: "fixed-point-off-the-conic-rejects-the-solve",
        points: [PARABOLA.points[0], PARABOLA.points[1], PARABOLA.points[2], (0.0, 3.0, true)],
        ..PARABOLA
    },
    Case {
        name: "incidence-moves-the-apex",
        points: [(-4.0, 0.0, true), (0.0, 6.0, false), (4.0, 0.0, true), (0.0, 5.0, true)],
        vertical_to: Some(1),
        ..PARABOLA
    },
    Case {
        name: "sampled-length-fraction-and-dimension-edit",
        fraction: Some(0.27),
        edit_fraction: Some(0.83),
        ..ASYMMETRIC
    },
    Case {
        name: "conic-length-fraction-at-the-end",
        fraction: Some(1.0),
        ..ASYMMETRIC
    },
    Case {
        name: "conic-length-fraction-drives-the-apex",
        points: [(0.0, 0.0, true), (2.7, 4.3, false), (9.0, 1.0, true), (0.0, 0.0, true)],
        fraction: Some(0.27),
        target_apex: Some((2.0, 5.0)),
        ..ASYMMETRIC
    },
];

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let make_point = |sketch: &mut Sketch, (x, y, fixed): Point| {
        let mut at = sketch.point(0).unwrap();
        at.x = x;
        at.y = y;
        let index = sketch.add_point(at, None).unwrap();
        sketch.points[index].fixed = fixed;
        index
    };
    let [a, apex, b] = [case.points[0], case.points[1], case.points[2]].map(|p| make_point(&mut sketch, p));
    let curve = sketch.add_curve(CurveKind::Conic { a, apex, b, rho: case.rho }, None).unwrap();
    let mut point = case.points[3];
    if let Some((x, y)) = case.target_apex {
        let mut target = sketch.clone();
        let mut at = target.point(apex).unwrap();
        at.x = x;
        at.y = y;
        target.points[apex].pos = at;
        let hit = point_along(&target, curve, case.fraction.unwrap()).unwrap();
        point.0 = hit.x;
        point.1 = hit.y;
    }
    let p = make_point(&mut sketch, point);
    let point_index = |index: usize| [a, apex, b, p][index];
    if let Some(anchor) = case.vertical_to {
        sketch.add_constraint(ConstraintKind::VerticalPoints { p, q: point_index(anchor) }, None).unwrap();
    }
    let kind = if let Some(at) = case.fraction { ConstraintKind::PointAlong { p, c: curve, at } }
        else { ConstraintKind::PointOnCurve { p, c: curve } };
    let relation = sketch.add_constraint(kind, None).unwrap();
    let report = solve(&mut sketch);
    let dof = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let positions = |sketch: &Sketch| [a, apex, b, p].map(|index| {
        let position = sketch.point(index).unwrap();
        format!("[{},{}]", position.x, position.y)
    }).join(",");
    let solved = positions(&sketch);
    let measured = point_along(&sketch, curve, 0.27).unwrap();
    let measured = format!("[{},{}]", measured.x, measured.y);
    let edited = case.edit_fraction.map_or("null".to_owned(), |at| {
        let binding = &mut sketch.constraints.iter_mut().find(|constraint| constraint.id == relation).unwrap().kind;
        let ConstraintKind::PointAlong { at: fraction, .. } = binding else { panic!("fixture fraction relation") };
        *fraction = at;
        let result = solve(&mut sketch);
        format!(r#"{{"fraction":{at},"succeeded":{},"positions":[{}]}}"#, result.ok(), positions(&sketch))
    });
    let inputs = [case.points[0], case.points[1], case.points[2], point].map(|(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).join(",");
    let number = |value: Option<f64>| value.map_or("null".to_owned(), |at| at.to_string());
    format!(r#"{{"name":"{}","points":[{inputs}],"rho":{},"fraction":{},"verticalTo":{},"degreesOfFreedom":{dof},"positions":[{solved}],"measured":{measured},"edited":{edited}}}"#,
        case.name, case.rho, number(case.fraction), number(case.vertical_to.map(|index| index as f64)))
}

fn main() {
    println!("[{}]", CASES.iter().map(capture).collect::<Vec<_>>().join(","));
}
