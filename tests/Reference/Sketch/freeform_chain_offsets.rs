use solidcraft_geom::Seg2Geom;
use solidcraft_sketch::{CurveKind, FreeformOffsetOutput, Sketch};

fn point(sketch: &mut Sketch, x: f64, y: f64) -> usize {
    let mut target = sketch.point(0).unwrap();
    (target.x, target.y) = (x, y);
    sketch.add_point(target, None).unwrap()
}

fn add_spline(sketch: &mut Sketch, pts: Vec<usize>, control: bool, periodic: bool) -> usize {
    sketch.add_curve(CurveKind::Spline { pts, control, degree: 3, periodic, nurbs: None, handles: vec![] }, None).unwrap()
}

fn stage(sketch: &Sketch, outputs: &[usize]) -> String {
    let mut kinds = Vec::new();
    let mut witnesses = Vec::new();
    let mut periodic = false;
    for &output in outputs {
        match sketch.curves[output].kind {
            CurveKind::Arc { .. } => kinds.push("\"arc\""),
            CurveKind::Spline { periodic: closed, .. } => {
                kinds.push("\"spline\"");
                periodic |= closed;
            }
            _ => panic!("unexpected offset geometry"),
        }
        let spans = sketch.exact_pieces(output);
        for fraction in [0., 0.137, 0.329, 0.521, 0.773, 1.] {
            let position = fraction * spans.len() as f64;
            let index = (position as usize).min(spans.len() - 1);
            let p = spans[index].point_at(position - index as f64);
            witnesses.push(format!("[{},{}]", p.x, p.y));
        }
    }
    format!(r#"{{"kinds":[{}],"periodic":{periodic},"witnesses":[{}]}}"#, kinds.join(","), witnesses.join(","))
}

fn observe(name: &str, stages: &[String]) -> String {
    format!(r#"{{"name":"{name}","accepted":true,"stages":[{}]}}"#, stages.join(","))
}

fn arch_and_line(distance: f64) -> String {
    let mut sketch = Sketch::new();
    let points = [(-20., 0.), (-10., 15.), (10., 15.), (20., 0.)].iter().map(|&(x,y)| point(&mut sketch, x, y)).collect::<Vec<_>>();
    let line = sketch.add_line_pts(points[3], points[0], None).unwrap();
    let arch = add_spline(&mut sketch, points, false, false);
    let order = [(arch, true), (line, true)];
    let out = sketch.offset_freeform_chain(&order, distance).unwrap();
    let baseline = stage(&sketch, &out);
    sketch.record_freeform_chain_offset(&order, &out, distance).unwrap();
    let ids = out.iter().map(|&i| sketch.curves[i].id.clone()).collect::<Vec<_>>();
    sketch.freeform_chain_offsets[0].distance = 2. * distance;
    sketch.refresh_offsets().unwrap();
    let addresses = ids.iter().map(|id| sketch.curve_index(id).unwrap()).collect::<Vec<_>>();
    let name = if distance > 0. { "rounded-spline-line-refresh" } else { "spline-line-inset" };
    observe(name, &[baseline, stage(&sketch, &addresses)])
}

fn analytic_sources_reversed() -> String {
    let mut sketch = Sketch::new();
    let a = point(&mut sketch, -8., 0.);
    let b = point(&mut sketch, 0., 0.);
    let center = point(&mut sketch, 0., 4.);
    let c = point(&mut sketch, 4., 4.);
    let apex = point(&mut sketch, 4., 8.);
    let d = point(&mut sketch, 8., 8.);
    let segment = sketch.add_line_pts(a, b, None).unwrap();
    let arc = sketch.add_curve(CurveKind::Arc {c: center, a: b, b: c}, None).unwrap();
    let conic = sketch.add_curve(CurveKind::Conic {a: c, b: d, apex, rho: 0.5}, None).unwrap();
    let out = sketch.offset_freeform_chain(&[(conic, false), (arc, false), (segment, false)], 0.75).unwrap();
    observe("reversed-line-arc-conic", &[stage(&sketch, &out)])
}

fn bezier_case(name: &str, paths: &[[(f64,f64);4]], distance: f64) -> String {
    let mut sketch = Sketch::new();
    let first = point(&mut sketch, paths[0][0].0, paths[0][0].1);
    let mut start = first;
    let mut order = Vec::new();
    for (index, points) in paths.iter().enumerate() {
        let a = point(&mut sketch, points[1].0, points[1].1);
        let b = point(&mut sketch, points[2].0, points[2].1);
        let end = if index + 1 == paths.len() { first } else { point(&mut sketch, points[3].0, points[3].1) };
        order.push((add_spline(&mut sketch, vec![start, a, b, end], true, false), true));
        start = end;
    }
    let out = sketch.offset_freeform_chain(&order, distance).unwrap();
    observe(name, &[stage(&sketch, &out)])
}

fn hairpin() -> String {
    let mut sketch = Sketch::new();
    let pts = [(-25., -26.), (2.6, 3.), (10.9, 10.7), (-13.9, -3.8)]
        .into_iter().map(|(x, y)| point(&mut sketch, x, y)).collect();
    let source = add_spline(&mut sketch, pts, false, false);
    let FreeformOffsetOutput::Unlinked(out) = sketch.offset_freeform(source, true, 0.6).unwrap() else {
        panic!("the reported hairpin has to be trimmed")
    };
    observe("open-hairpin", &[stage(&sketch, &out)])
}

fn closed_notch() -> String {
    let mut sketch = Sketch::new();
    let coords = [(0.,0.), (-1.6,12.8), (-7.4,23.4), (-4.8,26.6), (-8.6,39.), (2.8,41.6), (4.2,36.),
        (11.8,43.2), (17.2,43.2), (37.2,24.6), (38.6,23.), (35.8,16.4), (35.8,0.), (24.2,0.), (9.6,0.), (0.,0.)];
    let pts = coords.into_iter().map(|(x,y)| point(&mut sketch, x, y)).collect();
    let source = add_spline(&mut sketch, pts, false, true);
    let FreeformOffsetOutput::Unlinked(out) = sketch.offset_freeform(source, true, 1.26).unwrap() else {
        panic!("the reported notch has to be trimmed")
    };
    observe("closed-notch", &[stage(&sketch, &out)])
}

fn bad_gap() -> String {
    let mut sketch = Sketch::new();
    let [a, b, c, d] = [(0., 0.), (8., 0.), (9., 0.), (15., 1.)].map(|(x,y)| point(&mut sketch, x, y));
    let first = sketch.add_line_pts(a, b, None).unwrap();
    let second = sketch.add_line_pts(c, d, None).unwrap();
    let saved = sketch.clone();
    assert!(sketch.offset_freeform_chain(&[(first, true), (second, true)], 0.5).is_err());
    assert!(sketch == saved);
    r#"{"name":"refuses-gap","accepted":false,"stages":[]}"#.into()
}

fn main() {
    let oval = [
        [(30.,0.), (30.,8.), (14.,16.), (0.,16.)],
        [(0.,16.), (-12.,16.), (-30.,10.), (-30.,0.)],
        [(-30.,0.), (-30.,-9.), (-14.,-16.), (0.,-16.)],
        [(0.,-16.), (16.,-16.), (30.,-12.), (30.,0.)],
    ];
    let zero_handle = [
        [(0.,0.), (10.,-5.), (20.,-5.), (30.,0.)],
        [(30.,0.), (35.,10.), (35.,20.), (30.,30.)],
        [(30.,30.), (25.0002,40.), (10.,40.), (5.,35.)],
        [(5.,35.), (4.,31.), (8.,20.), (8.,20.)],
        [(8.,20.), (0.,15.), (-5.,5.), (0.,0.)],
    ];
    let outputs = [
        arch_and_line(1.), arch_and_line(-1.), analytic_sources_reversed(), bezier_case("periodic-oval", &oval, -3.),
        bezier_case("mixed-corners-and-stationary-tail", &zero_handle, 1.26), hairpin(), closed_notch(), bad_gap(),
    ];
    println!("[{}]", outputs.join(","));
}
