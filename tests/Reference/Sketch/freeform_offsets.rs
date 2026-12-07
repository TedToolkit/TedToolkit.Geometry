use solidcraft_geom::Seg2Geom;
use solidcraft_sketch::{CurveKind, Sketch};

fn point(sketch: &mut Sketch, x: f64, y: f64) -> usize {
    let mut location = sketch.point(0).unwrap();
    (location.x, location.y) = (x, y);
    sketch.add_point(location, None).unwrap()
}

fn ellipse() -> (Sketch, usize, usize) {
    let mut sketch = Sketch::new();
    let c = point(&mut sketch, 0., 0.);
    let m = point(&mut sketch, 10., 0.);
    let source = sketch.add_curve(CurveKind::Ellipse { c, m, r: 5. }, None).unwrap();
    (sketch, source, m)
}

fn stage(sketch: &Sketch, source: usize, output: usize, forward: bool, distance: f64) -> String {
    let base = sketch.exact_segs(source).unwrap();
    let curve = sketch.exact_segs(output).unwrap();
    let record = sketch.freeform_offsets.iter().find(|record| record.output == sketch.curves[output].id).unwrap();
    let start = curve[0].point_at(0.);
    let end = curve.last().unwrap().point_at(1.);
    let mut witnesses = Vec::new();
    for piece in &base {
        let sign = if forward { 1. } else { -1. };
        for t in [0.173, 0.371, 0.711] {
            let p = piece.point_at(t);
            let d = piece.derivative(t);
            let scale = sign * distance / d.x.hypot(d.y);
            let mut want = p;
            (want.x, want.y) = (p.x - scale * d.y, p.y + scale * d.x);
            let (actual, error) = curve.iter().map(|span| {
                let actual = span.point_at(span.closest_param(want));
                (actual, (actual.x - want.x).hypot(actual.y - want.y))
            }).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
            assert!(error <= 0.002);
            witnesses.push(format!("[{},{},{},{}]", want.x, want.y, actual.x, actual.y));
        }
    }
    format!(r#"{{"pieces":{},"divisions":{},"start":[{},{}],"end":[{},{}],"witnesses":[{}]}}"#,
        record.pieces, record.divisions, start.x, start.y, end.x, end.y, witnesses.join(","))
}

fn ellipse_refresh() -> String {
    let (mut sketch, source, axis) = ellipse();
    let output = sketch.add_freeform_offset(source, true, -1.).unwrap();
    let before = stage(&sketch, source, output, true, -1.);
    let old_nodes = sketch.curves[output].kind.point_ids();
    let old_divisions = sketch.freeform_offsets[0].divisions;
    sketch.points[axis].pos.x = 12.;
    sketch.refresh_offsets().unwrap();
    let factor = sketch.freeform_offsets[0].divisions / old_divisions;
    assert_eq!(sketch.curves[output].kind.point_ids().iter().step_by(factor).copied().collect::<Vec<_>>(), old_nodes);
    let after = stage(&sketch, source, output, true, -1.);
    format!(r#"{{"name":"ellipse-refresh","accepted":true,"stages":[{before},{after}]}}"#)
}

fn open(name: &str, forward: bool) -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 10., 0.);
    let middle = point(&mut sketch, 10., 5.);
    let b = point(&mut sketch, 0., 5.);
    let kind = if name == "reversed-conic" {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        CurveKind::Conic { a, b, apex: middle, rho: w / (1. + w) }
    } else {
        CurveKind::Spline { pts: vec![a, middle, b], control: name == "control-spline",
            degree: if name == "control-spline" { 2 } else { 3 }, periodic: false, nurbs: None, handles: vec![] }
    };
    let source = sketch.add_curve(kind, None).unwrap();
    let distance = if forward { -0.5 } else { 0.5 };
    let output = sketch.add_freeform_offset(source, forward, distance).unwrap();
    let sample = stage(&sketch, source, output, forward, distance);
    format!(r#"{{"name":"{name}","accepted":true,"stages":[{sample}]}}"#)
}

fn cusp() -> String {
    let (mut sketch, source, _) = ellipse();
    let before = sketch.clone();
    assert!(sketch.add_freeform_offset(source, true, 3.).is_err());
    assert!(sketch == before);
    r#"{"name":"refuses-cusp","accepted":false,"stages":[]}"#.into()
}

fn downstream_refinement() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, 10., 0.);
    let apex = point(&mut sketch, 10., 5.);
    let b = point(&mut sketch, 0., 5.);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let source = sketch.add_curve(CurveKind::Conic { a, b, apex, rho: w / (1. + w) }, None).unwrap();
    let first = sketch.add_freeform_offset(source, true, -1.).unwrap();
    let second = sketch.add_freeform_offset(first, true, -1.).unwrap();
    let old_nodes = [first, second].map(|curve| sketch.curves[curve].kind.point_ids());
    let old_pieces = sketch.freeform_offsets[1].pieces;
    let mut refined_at = None;
    for major in [12., 16., 20., 24., 32.] {
        sketch.points[a].pos.x = major;
        sketch.points[apex].pos.x = major;
        sketch.refresh_offsets().unwrap();
        if sketch.curves[first].kind.point_ids().len() > old_nodes[0].len() {
            refined_at = Some(major);
            break;
        }
    }
    let major = refined_at.expect("fixture must refine the upstream offset");
    for (curve, old) in [first, second].into_iter().zip(old_nodes) {
        let current = sketch.curves[curve].kind.point_ids();
        let factor = (current.len() - 1) / (old.len() - 1);
        assert_eq!(current.iter().step_by(factor).copied().collect::<Vec<_>>(), old);
    }
    let new_pieces = sketch.freeform_offsets[1].pieces;
    format!(r#"{{"name":"downstream-refinement","accepted":true,"major":{major},"source_pieces":[{old_pieces},{new_pieces}],"stages":[]}}"#)
}

fn main() {
    let cases = [ellipse_refresh(), open("reversed-conic", false), open("control-spline", true), open("fit-spline", true),
        cusp(), downstream_refinement()];
    println!("[{}]", cases.join(","));
}
