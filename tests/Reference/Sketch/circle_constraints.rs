use solidcraft_sketch::{ConstraintKind, Sketch, measure_dimension, solve};

type Point = (f64, f64, bool);
type Circle = (usize, f64, bool);
type Relation = (&'static str, usize, i32, f64);

struct Case {
    name: &'static str,
    points: &'static [Point],
    circles: &'static [Circle],
    constraints: &'static [Relation],
    center_distance_x: Option<f64>,
}

const CASES: &[Case] = &[
    Case {
        name: "free-circle",
        points: &[(2.0, 3.0, false)],
        circles: &[(0, 5.0, false)],
        constraints: &[],
        center_distance_x: None,
    },
    Case {
        name: "fixed-center-free-radius",
        points: &[(2.0, 3.0, true)],
        circles: &[(0, 2.0, false)],
        constraints: &[("Radius", 0, -1, 5.0)],
        center_distance_x: None,
    },
    Case {
        name: "diameter-and-center-dimension",
        points: &[(0.0, 0.0, true), (1.0, 4.0, false)],
        circles: &[(1, 1.0, false)],
        constraints: &[("Diameter", 0, -1, 8.0)],
        center_distance_x: Some(3.0),
    },
    Case {
        name: "concentric-and-equal-to-a-fixed-circle",
        points: &[(1.0, 3.0, false), (5.0, 7.0, false)],
        circles: &[(0, 5.0, true), (1, 3.0, false)],
        constraints: &[("Concentric", 0, 1, 0.0), ("EqualRadius", 0, 1, 0.0)],
        center_distance_x: None,
    },
    Case {
        name: "equal-radii-with-free-centers",
        points: &[(1.0, 3.0, false), (5.0, 7.0, false)],
        circles: &[(0, 2.0, false), (1, 6.0, false)],
        constraints: &[("EqualRadius", 0, 1, 0.0)],
        center_distance_x: None,
    },
    Case {
        name: "conflicting-circle-dimensions-preserve-centers-and-radii",
        points: &[(0.0, 0.0, true), (1.0, 4.0, false)],
        circles: &[(1, 2.0, false)],
        constraints: &[("Radius", 0, -1, 3.0), ("Diameter", 0, -1, 10.0)],
        center_distance_x: Some(3.0),
    },
    Case {
        name: "fixed-circle-refuses-a-new-radius",
        points: &[(1.0, 3.0, false)],
        circles: &[(0, 5.0, true)],
        constraints: &[("Radius", 0, -1, 3.0)],
        center_distance_x: None,
    },
    Case {
        name: "zero-radius-survives-at-the-minimum",
        points: &[(1.0, 3.0, true)],
        circles: &[(0, 5.0, false)],
        constraints: &[("Radius", 0, -1, 0.0)],
        center_distance_x: None,
    },
    Case {
        name: "consistent-radius-and-diameter",
        points: &[(1.0, 3.0, true)],
        circles: &[(0, 5.0, false)],
        constraints: &[("Radius", 0, -1, 3.0), ("Diameter", 0, -1, 6.0)],
        center_distance_x: None,
    },
];

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let origin = sketch.point(0).expect("the native sketch has an origin");
    let points: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        let mut position = origin;
        position.x = x;
        position.y = y;
        let id = sketch.add_point(position, None).expect("valid fixture point");
        sketch.points[id].fixed = fixed;
        id
    }).collect();

    let circles: Vec<_> = case.circles.iter().map(|&(center, radius, fixed)| {
        let center = points[center];
        let at = sketch.point(center).expect("valid circle center");
        let id = sketch.add_circle(at, radius, Some(center), None).expect("valid fixture circle");
        sketch.curves[id].fixed = fixed;
        id
    }).collect();
    for &(kind, first, second, value) in case.constraints {
        let c = circles[first];
        let constraint = match kind {
            "Radius" => ConstraintKind::Radius { c, value },
            "Diameter" => ConstraintKind::Diameter { c, value },
            "Concentric" => ConstraintKind::Concentric { a: c, b: circles[second as usize] },
            "EqualRadius" => ConstraintKind::Equal { a: c, b: circles[second as usize] },
            _ => panic!("unknown fixture circle relation {kind}"),
        };
        sketch.add_constraint(constraint, None).expect("valid fixture relation");
    }
    let point_constraint = case.center_distance_x.map(|value| {
        sketch.add_constraint(ConstraintKind::DistanceX { p: points[0], q: points[1], value }, None)
            .expect("valid fixture point distance");
        format!(r#"{{"kind":"DistanceX","first":0,"second":1,"value":{value}}}"#)
    }).unwrap_or_default();

    let report = solve(&mut sketch);
    let freedom = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let inputs: Vec<_> = case.points.iter().map(|&(x, y, fixed)| {
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)
    }).collect();
    let curves: Vec<_> = case.circles.iter().map(|&(center, radius, fixed)| {
        format!(r#"{{"center":{center},"radius":{radius},"isFixed":{fixed}}}"#)
    }).collect();
    let relations: Vec<_> = case.constraints.iter().map(|&(kind, first, second, value)| {
        format!(r#"{{"kind":"{kind}","first":{first},"second":{second},"value":{value}}}"#)
    }).collect();
    let positions: Vec<_> = points.iter().map(|&id| {
        let point = sketch.point(id).expect("point survives solving");
        format!("[{},{}]", point.x, point.y)
    }).collect();
    let dimensions: Vec<_> = circles.iter().map(|&c| {
        let radius = measure_dimension(&sketch, &ConstraintKind::Radius { c, value: 0.0 }).expect("valid radius");
        let diameter = measure_dimension(&sketch, &ConstraintKind::Diameter { c, value: 0.0 }).expect("valid diameter");
        format!("[{radius},{diameter}]")
    }).collect();

    format!(
        concat!(
            r#"{{"name":"{}","points":[{}],"pointConstraints":[{}],"circles":[{}],"circleConstraints":[{}],"#,
            r#""degreesOfFreedom":{},"positions":[{}],"dimensions":[{}]}}"#
        ),
        case.name, inputs.join(","), point_constraint, curves.join(","), relations.join(","),
        freedom, positions.join(","), dimensions.join(",")
    )
}

fn main() {
    let cases: Vec<_> = CASES.iter().map(capture).collect();
    println!("[{}]", cases.join(","));
}
