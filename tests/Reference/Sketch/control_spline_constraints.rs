use solidcraft_sketch::{ConstraintKind, CurveKind, Nurbs, Sketch, point_along, solve};

type Point = (f64, f64, bool);
type Basis = (&'static [f64], &'static [f64]);

struct Case {
    name: &'static str,
    points: &'static [Point],
    controls: usize,
    degree: u8,
    fixed: bool,
    periodic: bool,
    basis: Option<Basis>,
    fractions: &'static [f64],
    vertical_to: Option<usize>,
    target_control: Option<(usize, f64, f64)>,
    exact_incidence: Option<f64>,
    edit_fraction: Option<f64>,
}

const BASE: Case = Case {
    name: "",
    points: &[(-4.0, 0.0, false), (0.0, 8.0, false), (4.0, 0.0, false), (0.0, 7.0, false)],
    controls: 3,
    degree: 2,
    fixed: true,
    periodic: false,
    basis: None,
    fractions: &[],
    vertical_to: None,
    target_control: None,
    exact_incidence: None,
    edit_fraction: None,
};

const CASES: &[Case] = &[
    Case { name: "interior-incidence-on-a-clamped-polynomial", ..BASE },
    Case {
        name: "incidence-moves-an-open-control-point",
        points: &[(-4.0, 0.0, true), (0.0, 6.0, false), (4.0, 0.0, true), (0.0, 5.0, true)],
        fixed: false, vertical_to: Some(1), ..BASE
    },
    Case {
        name: "nonuniform-cubic-length-fractions-and-fraction-edit",
        points: &[(0.0, 0.0, false), (1.0, 4.0, false), (4.0, 6.0, false), (6.0, 0.0, false),
                  (8.0, -1.0, false), (12.0, 3.0, false), (1.0, -5.0, false), (5.0, 2.0, false)],
        controls: 6, degree: 3,
        basis: Some((&[2.0, 2.0, 2.0, 2.0, 3.5, 5.5, 9.0, 9.0, 9.0, 9.0], &[])),
        fractions: &[0.19, 0.62], edit_fraction: Some(0.91), ..BASE
    },
    Case {
        name: "weighted-quadratic-fractions-use-unit-end-weight-charts",
        points: &[(0.0, 0.0, false), (1.0, 5.0, false), (6.0, 3.0, false), (8.0, 1.0, false),
                  (1.0, -3.0, false), (6.0, 5.0, false)],
        controls: 4,
        basis: Some((&[0.0, 0.0, 0.0, 0.38, 1.0, 1.0, 1.0], &[0.9, 2.8, 0.5, 1.8])),
        fractions: &[0.24, 0.77], ..BASE
    },
    Case {
        name: "weighted-cubic-incidence-uses-the-exact-spline",
        points: &[(0.0, 0.0, false), (1.0, 5.0, false), (6.0, 3.0, false), (8.0, 1.0, false), (0.0, 0.0, true)],
        controls: 4, degree: 3,
        basis: Some((&[3.0, 3.0, 3.0, 3.0, 11.0, 11.0, 11.0, 11.0], &[1.0, 3.0, 0.53, 2.0])),
        exact_incidence: Some(0.437), ..BASE
    },
    Case {
        name: "periodic-cubic-length-fractions-close-the-seam",
        points: &[(-3.0, 0.0, false), (2.0, -1.0, false), (4.0, 4.0, false), (-1.0, 5.0, false),
                  (0.0, 0.0, false), (2.0, 2.0, false), (1.0, 1.0, false), (2.0, 2.0, false)],
        controls: 4, degree: 3, periodic: true,
        fractions: &[0.0, 0.37, 0.82, 1.0], ..BASE
    },
    Case {
        name: "length-fraction-moves-an-asymmetric-control",
        points: &[(0.0, 0.0, true), (3.2, 4.1, false), (9.0, 1.0, true), (0.0, 0.0, true)],
        fixed: false, fractions: &[0.32], target_control: Some((1, 2.0, 5.0)), ..BASE
    },
    Case {
        name: "contradictory-fixed-incidence-retains-all-controls",
        points: &[(-4.0, 0.0, false), (0.0, 8.0, false), (4.0, 0.0, false), (0.0, 3.0, true)],
        ..BASE
    },
];

fn array(items: impl IntoIterator<Item = String>) -> String {
    format!("[{}]", items.into_iter().collect::<Vec<_>>().join(","))
}

fn capture(case: &Case) -> String {
    let mut sketch = Sketch::new();
    let mut inputs = case.points.to_vec();
    let points: Vec<_> = inputs.iter().map(|&(x, y, fixed)| {
        let mut at = sketch.point(0).unwrap();
        at.x = x;
        at.y = y;
        let id = sketch.add_point(at, None).unwrap();
        sketch.points[id].fixed = fixed;
        id
    }).collect();
    let point = points[case.controls];
    let controls = points[..case.controls].to_vec();
    let nurbs = case.basis.map(|(knots, weights)| Nurbs { knots: knots.to_vec(), weights: weights.to_vec() });
    let curve = sketch.add_curve(CurveKind::Spline { pts: controls.clone(), control: true, degree: case.degree,
        periodic: case.periodic, nurbs: nurbs.clone(), handles: vec![] }, None).unwrap();
    sketch.curves[curve].fixed = case.fixed;
    if let Some(parameter) = case.exact_incidence {
        let polygon: Vec<_> = controls.iter().map(|&index| sketch.point(index).unwrap()).collect();
        let hit = nurbs.as_ref().unwrap().point(&polygon, case.degree, parameter).unwrap();
        sketch.points[point].pos = hit;
        inputs[case.controls].0 = hit.x;
        inputs[case.controls].1 = hit.y;
    }
    if let Some((control, x, y)) = case.target_control {
        let mut target = sketch.clone();
        target.points[controls[control]].pos.x = x;
        target.points[controls[control]].pos.y = y;
        let hit = point_along(&target, curve, case.fractions[0]).unwrap();
        sketch.points[point].pos = hit;
        inputs[case.controls].0 = hit.x;
        inputs[case.controls].1 = hit.y;
    }
    if let Some(anchor) = case.vertical_to {
        sketch.add_constraint(ConstraintKind::VerticalPoints { p: point, q: points[anchor] }, None).unwrap();
    }
    if case.fractions.is_empty() {
        sketch.add_constraint(ConstraintKind::PointOnCurve { p: point, c: curve }, None).unwrap();
    }
    let relations: Vec<_> = case.fractions.iter().zip(&points[case.controls..]).map(|(&at, &p)| {
        sketch.add_constraint(ConstraintKind::PointAlong { p, c: curve, at }, None).unwrap()
    }).collect();
    let report = solve(&mut sketch);
    let dof = if report.ok() { report.dof.to_string() } else { "null".to_owned() };
    let positions = |sketch: &Sketch| array(points.iter().map(|&id| {
        let at = sketch.point(id).unwrap();
        format!("[{},{}]", at.x, at.y)
    }));
    let solved = positions(&sketch);
    let measurements = array([0.0, 0.21, 0.68, 1.0].into_iter().map(|at| {
        if let Some(point) = point_along(&sketch, curve, at) {
            return format!("[{},{}]", point.x, point.y);
        }

        // A weighted cubic has no native profile piece. Use pinned exact evaluations as a
        // separate oracle for the managed length-fraction extension.
        let definition = nurbs.as_ref().expect("general rational fixture");
        let polygon: Vec<_> = controls.iter().map(|&index| sketch.point(index).unwrap()).collect();
        let lo = definition.knots[usize::from(case.degree)];
        let hi = definition.knots[controls.len()];
        let evaluate = |t| definition.point(&polygon, case.degree, (t - lo) / (hi - lo)).unwrap();
        let mut samples = vec![(lo, 0.0)];
        let mut previous = evaluate(lo);
        let mut length = 0.0;
        for pair in definition.knots.windows(2).filter(|pair| pair[0] < pair[1]) {
            for step in 1..=64 {
                let t = pair[0] + (pair[1] - pair[0]) * step as f64 / 64.0;
                let point = evaluate(t);
                length += (point.x - previous.x).hypot(point.y - previous.y);
                previous = point;
                samples.push((t, length));
            }
        }
        let travel = at * length;
        let pair = samples.windows(2).find(|pair| travel <= pair[1].1).unwrap();
        let blended = pair[0].0 + (pair[1].0 - pair[0].0) * (travel - pair[0].1) / (pair[1].1 - pair[0].1);
        let point = evaluate(blended);
        format!("[{},{}]", point.x, point.y)
    }));
    let edit = case.edit_fraction.map_or("null".to_owned(), |new_fraction| {
        let constraint = sketch.constraints.iter_mut().find(|constraint| constraint.id == relations[0]).unwrap();
        let ConstraintKind::PointAlong { at, .. } = &mut constraint.kind else { panic!("fixture relation") };
        *at = new_fraction;
        let report = solve(&mut sketch);
        format!(r#"{{"fraction":{new_fraction},"succeeded":{},"positions":{}}}"#, report.ok(), positions(&sketch))
    });
    let inputs = array(inputs.into_iter().map(|(x, y, fixed)|
        format!(r#"{{"x":{x},"y":{y},"isFixed":{fixed}}}"#)));
    let (knots, weights) = case.basis.unwrap_or((&[], &[]));
    let vertical = case.vertical_to.map_or("null".to_owned(), |anchor| anchor.to_string());
    let exact = case.exact_incidence.map_or("null".to_owned(), |parameter| parameter.to_string());
    format!(concat!(r#"{{"name":"{}","points":{inputs},"controls":{},"degree":{},"fixed":{},"periodic":{},"#,
        r#""knots":{},"weights":{},"fractions":{},"verticalTo":{vertical},"exactIncidence":{exact},"#,
        r#""degreesOfFreedom":{dof},"positions":{solved},"measurements":{measurements},"edit":{edit}}}"#),
        case.name, case.controls, case.degree, case.fixed, case.periodic,
        array(knots.iter().map(ToString::to_string)), array(weights.iter().map(ToString::to_string)),
        array(case.fractions.iter().map(ToString::to_string)),
        inputs=inputs, vertical=vertical, exact=exact, dof=dof, solved=solved, measurements=measurements, edit=edit)
}

fn main() {
    println!("{}", array(CASES.iter().map(capture)));
}
