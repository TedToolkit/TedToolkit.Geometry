use solidcraft_sketch::{ConstraintKind, CurveKind, Sketch, point_along, solve};

type Point = (f64, f64, bool);

struct Case {
    name: &'static str,
    points: &'static [Point],
    sites: &'static [usize],
    handles: &'static [usize],
    fixed: bool,
    periodic: bool,
    incidence: Option<usize>,
    along: &'static [(usize, f64)],
    target_point: Option<(usize, f64, f64)>,
    vertical: Option<(usize, usize)>,
    coincidence: Option<(usize, usize)>,
    edit_fraction: Option<f64>,
}

const BASE: Case = Case {
    name: "",
    points: &[(-4.0, 0.0, false), (0.0, 5.0, false), (4.0, 0.0, false), (0.0, 8.0, false)],
    sites: &[0, 1, 2], handles: &[], periodic: false, fixed: true,
    incidence: None, along: &[], target_point: None, vertical: None, coincidence: None, edit_fraction: None,
};

const CASES: &[Case] = &[
    Case { name: "free-point-meets-an-open-natural-fit", incidence: Some(3), ..BASE },
    Case {
        name: "open-fit-length-fractions-and-fraction-edit",
        points: &[(0.0, 0.0, false), (1.0, 3.0, false), (7.0, 1.0, false), (10.0, -1.0, false),
                  (0.0, 7.0, false), (2.0, 2.0, false)],
        sites: &[0, 1, 2, 3], along: &[(4, 0.19), (5, 0.71)], edit_fraction: Some(0.91), ..BASE
    },
    Case {
        name: "incidence-drives-a-fit-site",
        points: &[(-4.0, 0.0, true), (0.0, 4.0, false), (4.0, 0.0, true), (0.0, 6.0, true)],
        incidence: Some(3), fixed: false, vertical: Some((1, 3)), ..BASE
    },
    Case {
        name: "length-fraction-drives-a-fit-site",
        points: &[(0.0, 0.0, true), (2.2, 4.2, false), (7.0, 1.0, true), (0.0, 0.0, true)],
        along: &[(3, 0.32)], target_point: Some((1, 2.0, 5.0)), fixed: false, ..BASE
    },
    Case {
        name: "open-tangent-handles-use-adjacent-chord-lengths",
        points: &[(0.0, 0.0, false), (2.0, 3.0, false), (8.0, 1.0, false),
                  (0.5, 1.0, false), (3.0, 3.4, false), (7.5, 2.0, false),
                  (2.0, 6.0, false), (1.0, 8.0, false)],
        handles: &[3, 4, 5], along: &[(6, 0.22), (7, 0.67)], ..BASE
    },
    Case {
        name: "length-fraction-drives-a-tangent-handle",
        points: &[(0.0, 0.0, true), (6.0, 0.0, true), (2.0, 3.0, false), (4.0, -0.3, true), (0.0, 0.0, true)],
        sites: &[0, 1], handles: &[2, 3], along: &[(4, 0.30)], target_point: Some((2, 1.5, 4.2)),
        fixed: false, ..BASE
    },
    Case {
        name: "periodic-natural-fit-closes-distinct-site-addresses",
        points: &[(-3.0, 0.0, true), (2.0, -1.0, true), (4.0, 4.0, true), (-1.0, 5.0, true),
                  (-3.0, 0.0, false), (2.0, 3.0, false), (1.0, 1.0, false), (0.0, 0.0, false)],
        sites: &[0, 1, 2, 3, 4], periodic: true, fixed: false, along: &[(5, 0.0), (6, 0.48), (7, 1.0)], ..BASE
    },
    Case {
        name: "periodic-fit-has-one-handle-per-nonrepeated-site",
        points: &[(-3.0, 0.0, false), (2.0, -1.0, false), (4.0, 4.0, false), (-1.0, 5.0, false), (-3.0, 0.0, false),
                  (-2.0, -1.0, false), (3.0, -0.4, false), (3.2, 5.0, false), (-2.0, 4.0, false),
                  (2.0, 2.0, false), (3.0, 2.0, false)],
        sites: &[0, 1, 2, 3, 4], handles: &[5, 6, 7, 8], periodic: true, along: &[(9, 0.12), (10, 0.88)], ..BASE
    },
    Case {
        name: "periodic-fit-refuses-a-collapsed-chord",
        points: &[(0.0, 0.0, true), (3.0, 0.0, false), (0.0, 4.0, true), (0.0, 0.0, false)],
        sites: &[0, 1, 2, 3], periodic: true, fixed: false, coincidence: Some((0, 1)), ..BASE
    },
    Case {
        name: "contradictory-fixed-point-leaves-the-fit-alone",
        points: &[(-4.0, 0.0, false), (0.0, 5.0, false), (4.0, 0.0, false), (0.0, 4.0, true)],
        incidence: Some(3), ..BASE
    },
];

fn array(items: impl IntoIterator<Item = String>) -> String {
    format!("[{}]", items.into_iter().collect::<Vec<_>>().join(","))
}

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let mut input = case.points.to_vec();
    let points: Vec<_> = input.iter().map(|&(x, y, fixed)| {
        let mut at = sketch.point(0).unwrap();
        at.x = x;
        at.y = y;
        let index = sketch.add_point(at, None).unwrap();
        sketch.points[index].fixed = fixed;
        index
    }).collect();
    let curve = sketch.add_curve(CurveKind::Spline {
        pts: case.sites.iter().map(|&index| points[index]).collect(), control: false,
        degree: 3, periodic: case.periodic, nurbs: None,
        handles: case.handles.iter().map(|&index| points[index]).collect(),
    }, None).unwrap();
    sketch.curves[curve].fixed = case.fixed;
    if let Some((target, x, y)) = case.target_point {
        let mut shape = sketch.clone();
        shape.points[points[target]].pos.x = x;
        shape.points[points[target]].pos.y = y;
        let (index, fraction) = case.along[0];
        let witness = point_along(&shape, curve, fraction).unwrap();
        sketch.points[points[index]].pos = witness;
        input[index].0 = witness.x;
        input[index].1 = witness.y;
    }
    if let Some(p) = case.incidence {
        sketch.add_constraint(ConstraintKind::PointOnCurve { p: points[p], c: curve }, None).unwrap();
    }
    let along: Vec<_> = case.along.iter().map(|&(point, fraction)| {
        sketch.add_constraint(ConstraintKind::PointAlong { p: points[point], c: curve, at: fraction }, None).unwrap()
    }).collect();
    if let Some((p, q)) = case.vertical {
        sketch.add_constraint(ConstraintKind::VerticalPoints { p: points[p], q: points[q] }, None).unwrap();
    }
    if let Some((p, q)) = case.coincidence {
        sketch.add_constraint(ConstraintKind::Coincident { p: points[p], q: points[q] }, None).unwrap();
    }
    let report = solve(&mut sketch);
    let dof = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let positions = |sketch: &Sketch| array(points.iter().map(|&id| {
        let at = sketch.point(id).unwrap();
        format!("[{},{}]", at.x, at.y)
    }));
    let solved = positions(&sketch);
    let measurements = array([0.0, 0.21, 0.68, 1.0].into_iter().map(|at| {
        point_along(&sketch, curve, at).map_or("null".to_owned(), |p| format!("[{},{}]", p.x, p.y))
    }));
    let edited = case.edit_fraction.map_or("null".to_owned(), |fraction| {
        let binding = &mut sketch.constraints.iter_mut().find(|item| item.id == along[0]).unwrap().kind;
        let ConstraintKind::PointAlong { at, .. } = binding else { panic!("fixture relation") };
        *at = fraction;
        let report = solve(&mut sketch);
        format!(r#"{{"fraction":{fraction},"succeeded":{},"positions":{}}}"#, report.ok(), positions(&sketch))
    });
    let inputs = array(input.into_iter().map(|(x, y, fixed)|
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)));
    let bindings = array(case.along.iter().map(|&(point, fraction)|
        format!(r#"{{"point":{point},"fraction":{fraction}}}"#)));
    let option_pair = |pair: Option<(usize, usize)>| pair.map_or("null".to_owned(), |(p,q)| format!("[{p},{q}]"));
    format!(concat!(r#"{{"name":"{}","points":{},"sites":{},"handles":{},"fixed":{},"periodic":{},"incidence":{},"along":{},"#,
        r#""vertical":{},"coincidence":{},"degreesOfFreedom":{},"positions":{},"measurements":{},"edited":{}}}"#),
        case.name, inputs, array(case.sites.iter().map(ToString::to_string)), array(case.handles.iter().map(ToString::to_string)),
        case.fixed, case.periodic, case.incidence.map_or("null".to_owned(), |p| p.to_string()), bindings,
        option_pair(case.vertical), option_pair(case.coincidence), dof, solved, measurements, edited)
}

fn main() {
    println!("{}", array(CASES.iter().map(capture)));
}
