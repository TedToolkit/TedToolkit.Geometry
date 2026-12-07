use solidcraft_sketch::{ConstraintKind, CurveKind, Sketch, point_along, solve, solve_after_value_edit};

type Point = (f64, f64, bool);
type Ellipse = (usize, usize, f64, bool);

struct Case {
    name: &'static str,
    points: &'static [Point],
    ellipses: &'static [Ellipse],
    incidences: &'static [(usize, usize)],
    along: &'static [(usize, usize, f64)],
    horizontal: Option<(usize, usize)>,
    radius: Option<(usize, f64)>,
    equal: Option<(usize, usize)>,
    edit_radius: Option<f64>,
    target_tip: Option<(f64, f64)>,
}

const BASE: Case = Case {
    name: "",
    points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 3.0, true)],
    ellipses: &[(0, 1, 2.0, false)],
    incidences: &[],
    along: &[],
    horizontal: None,
    radius: None,
    equal: None,
    edit_radius: None,
    target_tip: None,
};

const CASES: &[Case] = &[
    Case {
        name: "unconstrained-perpendicular-radius",
        ..BASE
    },
    Case {
        name: "incidence-on-a-rotated-fixed-ellipse",
        points: &[(2.0, -1.0, false), (5.0, 3.0, false), (8.0, 7.0, false)],
        ellipses: &[(0, 1, 2.0, true)],
        incidences: &[(2, 0)],
        ..BASE
    },
    Case {
        name: "incidence-drives-a-free-perpendicular-radius",
        incidences: &[(2, 0)],
        ..BASE
    },
    Case {
        name: "radius-dimension-and-edit-keep-the-point-on-the-quarter",
        points: &[(0.0, 0.0, true), (5.0, 0.0, true), (0.0, 4.0, false)],
        along: &[(2, 0, 0.25)],
        radius: Some((0, 3.1)),
        edit_radius: Some(1.25),
        ..BASE
    },
    Case {
        name: "length-fractions-across-a-rotated-ellipse",
        points: &[(2.0, -1.0, true), (5.0, 3.0, true), (-8.0, 9.0, false), (0.0, 0.0, false),
                  (9.0, 8.0, false), (1.0, 5.0, false), (8.0, 8.0, false), (-2.0, 3.0, false)],
        ellipses: &[(0, 1, 7.0, true)],
        along: &[(2, 0, 0.0), (3, 0, 0.18), (4, 0, 0.32), (5, 0, 0.61), (6, 0, 0.82), (7, 0, 1.0)],
        ..BASE
    },
    Case {
        name: "length-fraction-drives-a-rotating-axis",
        points: &[(0.0, 0.0, true), (4.0, 0.8, false), (0.0, 3.0, true)],
        along: &[(2, 0, 0.18)],
        radius: Some((0, 2.0)),
        target_tip: Some((5.0, 2.0)),
        ..BASE
    },
    Case {
        name: "equal-ellipses-share-both-semiaxes",
        points: &[(0.0, 0.0, false), (5.0, 0.0, false), (10.0, 0.0, true), (13.0, 0.0, false)],
        ellipses: &[(0, 1, 2.0, true), (2, 3, 1.4, false)],
        horizontal: Some((2, 3)),
        equal: Some((0, 1)),
        ..BASE
    },
    Case {
        name: "fixed-ellipse-refuses-a-contradictory-point",
        ellipses: &[(0, 1, 2.0, true)],
        incidences: &[(2, 0)],
        ..BASE
    },
];

fn array(items: impl IntoIterator<Item = String>) -> String {
    format!("[{}]", items.into_iter().collect::<Vec<_>>().join(","))
}

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let mut input_points = case.points.to_vec();
    let points: Vec<_> = input_points.iter().map(|&(x, y, fixed)| {
        let mut at = sketch.point(0).unwrap();
        at.x = x;
        at.y = y;
        let index = sketch.add_point(at, None).unwrap();
        sketch.points[index].fixed = fixed;
        index
    }).collect();
    let ellipses: Vec<_> = case.ellipses.iter().map(|&(center, tip, radius, fixed)| {
        let index = sketch.add_curve(CurveKind::Ellipse { c: points[center], m: points[tip], r: radius }, None).unwrap();
        sketch.curves[index].fixed = fixed;
        index
    }).collect();
    if let Some((x, y)) = case.target_tip {
        let mut target = sketch.clone();
        target.points[points[1]].pos.x = x;
        target.points[points[1]].pos.y = y;
        let (p, e, fraction) = case.along[0];
        let at = point_along(&target, ellipses[e], fraction).unwrap();
        sketch.points[points[p]].pos = at;
        input_points[p].0 = at.x;
        input_points[p].1 = at.y;
    }
    let mut bindings = Vec::new();
    for &(point, ellipse) in case.incidences {
        sketch.add_constraint(ConstraintKind::PointOnCurve { p: points[point], c: ellipses[ellipse] }, None).unwrap();
        bindings.push(format!(r#"{{"point":{point},"ellipse":{ellipse},"fraction":null}}"#));
    }
    for &(point, ellipse, fraction) in case.along {
        sketch.add_constraint(ConstraintKind::PointAlong { p: points[point], c: ellipses[ellipse], at: fraction }, None).unwrap();
        bindings.push(format!(r#"{{"point":{point},"ellipse":{ellipse},"fraction":{fraction}}}"#));
    }
    let pair = |value: Option<(usize, usize)>| value.map_or("null".to_owned(), |(a, b)| format!("[{a},{b}]"));
    if let Some((p, q)) = case.horizontal {
        sketch.add_constraint(ConstraintKind::HorizontalPoints { p: points[p], q: points[q] }, None).unwrap();
    }
    if let Some((a, b)) = case.equal {
        sketch.add_constraint(ConstraintKind::Equal { a: ellipses[a], b: ellipses[b] }, None).unwrap();
    }
    let radius_id = case.radius.map(|(ellipse, radius)| {
        sketch.add_constraint(ConstraintKind::Radius { c: ellipses[ellipse], value: radius }, None).unwrap()
    });
    let report = solve(&mut sketch);
    let dof = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let positions = |sketch: &Sketch| array(points.iter().map(|&index| {
        let p = sketch.point(index).unwrap();
        format!("[{},{}]", p.x, p.y)
    }));
    let radii = |sketch: &Sketch| array(ellipses.iter().map(|&index| {
        let CurveKind::Ellipse { r, .. } = sketch.curves[index].kind else { panic!("ellipse fixture") };
        r.to_string()
    }));
    let measurements = array([0.18, 0.32, 0.61, 0.82].into_iter().map(|at| {
        let p = point_along(&sketch, ellipses[0], at).unwrap();
        format!("[{},{}]", p.x, p.y)
    }));
    let solved = positions(&sketch);
    let solved_radii = radii(&sketch);
    let edited = case.edit_radius.map_or("null".to_owned(), |value| {
        let old = sketch.driving_values();
        let id = radius_id.unwrap();
        sketch.constraints.iter_mut().find(|constraint| constraint.id == id).unwrap().kind.set_value(value);
        let report = solve_after_value_edit(&mut sketch, &old);
        format!(r#"{{"value":{value},"succeeded":{},"positions":{},"radii":{}}}"#, report.ok(), positions(&sketch), radii(&sketch))
    });
    let input_points = array(input_points.into_iter().map(|(x, y, fixed)| format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)));
    let input_ellipses = array(case.ellipses.iter().map(|&(center, tip, radius, fixed)| {
        format!(r#"{{"center":{center},"majorAxisEnd":{tip},"minorRadius":{radius},"isFixed":{fixed}}}"#)
    }));
    let input_radius = case.radius.map_or("null".to_owned(), |(ellipse, value)| format!(r#"{{"ellipse":{ellipse},"value":{value}}}"#));
    format!(concat!(r#"{{"name":"{}","points":{},"ellipses":{},"bindings":{},"horizontal":{},"equal":{},"radius":{},"#,
        r#""degreesOfFreedom":{},"positions":{},"radii":{},"measurements":{},"edited":{}}}"#),
        case.name, input_points, input_ellipses, array(bindings), pair(case.horizontal), pair(case.equal), input_radius,
        dof, solved, solved_radii, measurements, edited)
}

fn main() {
    println!("{}", array(CASES.iter().map(capture)));
}
