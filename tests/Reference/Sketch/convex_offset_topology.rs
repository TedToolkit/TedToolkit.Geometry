use solidcraft_sketch::{ConstraintKind, CurveKind, OffsetChain, Sketch};

const X: f64 = 38.;
const Y: f64 = 33.;

fn coordinates(radii: [f64; 4]) -> [(f64, f64); 12] {
    let [a, b, c, d] = radii;
    [(-X + d, -Y), (X - a, -Y), (X, -Y + a), (X, Y - b), (X - b, Y), (-X + c, Y), (-X, Y - c), (-X, -Y + d),
     (X - a, -Y + a), (X - b, Y - b), (-X + c, Y - c), (-X + d, -Y + d)]
}

fn rounded(radii: [f64; 4]) -> (Sketch, Vec<(String, bool)>) {
    let mut sketch = Sketch::new();
    let coordinates = coordinates(radii);
    let points: Vec<_> = coordinates.iter().map(|&(x, y)| {
        let mut p = sketch.point(0).unwrap();
        (p.x, p.y) = (x, y);
        let i = sketch.add_point(p, None).unwrap();
        sketch.points[i].fixed = true;
        i
    }).collect();
    let mut sources = Vec::new();
    for i in 0..8 {
        let a = points[i];
        let b = points[(i + 1) % 8];
        let curve = if i % 2 == 0 {
            sketch.add_line_pts(a, b, None).unwrap()
        } else {
            let center = points[8 + i / 2];
            sketch.add_arc(sketch.point(center).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(),
                [Some(center), Some(a), Some(b)], None).unwrap()
        };
        sources.push((sketch.curves[curve].id.clone(), true));
    }
    (sketch, sources)
}

fn resize(sketch: &mut Sketch, radii: [f64; 4]) {
    for (point, (x, y)) in sketch.points.iter_mut().skip(1).zip(coordinates(radii)) {
        (point.pos.x, point.pos.y) = (x, y);
    }
}

fn stage(sketch: &Sketch) -> String {
    let topology = sketch.offsets[0].topology.as_ref().unwrap();
    let role_points: Vec<_> = topology.roles.iter().map(|role| {
        let p = sketch.point(sketch.resolve_point(&role.start).unwrap()).unwrap();
        format!("[{},{}]", p.x, p.y)
    }).collect();
    let active: Vec<_> = topology.roles.iter().map(|role| (!role.retired).to_string()).collect();
    format!(r#"{{"points":[{}],"active":[{}]}}"#, role_points.join(","), active.join(","))
}

fn life_cycle() -> String {
    let (mut sketch, sources) = rounded([2.; 4]);
    let made = sketch.add_convex_offset(sources, 1.4).unwrap();
    let reserved = sketch.offsets[0].topology.as_ref().unwrap().roles.clone();
    let full = stage(&sketch);
    resize(&mut sketch, [1.; 4]);
    sketch.refresh_offsets().unwrap();
    assert_eq!(sketch.offset_boundary(&made.association).unwrap().len(), 4);
    let dormant = stage(&sketch);
    resize(&mut sketch, [2.; 4]);
    sketch.refresh_offsets().unwrap();
    assert_eq!(sketch.offset_boundary(&made.association).unwrap(), made.curves);
    assert_eq!(sketch.offsets[0].topology.as_ref().unwrap().roles, reserved);
    let back = stage(&sketch);
    format!(r#"{{"name":"extinction-and-resurrection","accepted":true,"stages":[{full},{dormant},{back}]}}"#)
}

fn clockwise_exact() -> String {
    let (mut sketch, mut sources) = rounded([1.4; 4]);
    sources.reverse();
    for (_, forward) in &mut sources { *forward = false; }
    sketch.add_convex_offset(sources, -1.4).unwrap();
    format!(r#"{{"name":"clockwise-exact-radius-threshold","accepted":true,"stages":[{}]}}"#, stage(&sketch))
}

fn selectively_retire(attachment_to_retiring_arc: bool) -> String {
    let (mut sketch, sources) = rounded([2.; 4]);
    let made = sketch.add_convex_offset(sources, 1.4).unwrap();
    let role = if attachment_to_retiring_arc { 1 } else { 3 };
    let curve = sketch.curve_index(&made.curves[role]).unwrap();
    let id = sketch.add_constraint(ConstraintKind::Radius { c: curve, value: 0.6 }, None).unwrap();
    resize(&mut sketch, [1., 2., 2., 2.]);
    let before = sketch.clone();
    let result = sketch.refresh_offsets();
    let (name, accepted) = if attachment_to_retiring_arc {
        assert!(result.unwrap_err().to_string().contains("constraint"));
        assert!(sketch == before);
        ("referenced-arc-cannot-retire", false)
    } else {
        result.unwrap();
        let retained = sketch.curve_index(&made.curves[role]).unwrap();
        assert_ne!(retained, curve);
        assert!(matches!(sketch.constraints.iter().find(|c| c.id == id).unwrap().kind,
            ConstraintKind::Radius { c, .. } if c == retained));
        ("surviving-arc-is-rebound", true)
    };
    format!(r#"{{"name":"{name}","accepted":{accepted},"stages":[{}]}}"#, stage(&sketch))
}

fn translated() -> String {
    let (mut sketch, sources) = rounded([1.; 4]);
    let (s, c) = 0.317_f64.sin_cos();
    for point in &mut sketch.points {
        let (x, y) = (point.pos.x, point.pos.y);
        (point.pos.x, point.pos.y) = (1e6 + c * x - s * y, -2e6 + s * x + c * y);
    }
    sketch.add_convex_offset(sources, 1.4).unwrap();
    format!(r#"{{"name":"rotated-and-translated-convex-support","accepted":true,"stages":[{}]}}"#, stage(&sketch))
}

fn detach() -> String {
    let (mut sketch, sources) = rounded([2.; 4]);
    let made = sketch.add_convex_offset(sources, 1.4).unwrap();
    let saved = stage(&sketch);
    let output = made.curves[1].clone();
    let arc = sketch.curve_index(&output).unwrap();
    let CurveKind::Arc { c: original, .. } = sketch.curves[arc].kind else { panic!("expected first offset arc") };
    sketch.break_offset_topology(&made.association).unwrap();
    let arc = sketch.curve_index(&output).unwrap();
    let CurveKind::Arc { c, .. } = sketch.curves[arc].kind else { panic!("expected detached arc") };
    assert_ne!(c, original);
    let before = sketch.point(c).unwrap();
    resize(&mut sketch, [1.; 4]);
    assert_eq!(sketch.point(c).unwrap(), before);
    format!(r#"{{"name":"detached-arc-keeps-its-center","accepted":true,"stages":[{saved}]}}"#)
}

fn has_dependent() -> String {
    let (mut sketch, sources) = rounded([2.; 4]);
    let made = sketch.add_convex_offset(sources, 1.4).unwrap();
    let source = made.curves[1].clone();
    let arc = sketch.curve_index(&source).unwrap();
    let CurveKind::Arc { c, a, b } = sketch.curves[arc].kind else { panic!("expected offset arc") };
    let output = sketch.add_arc(sketch.point(c).unwrap(), sketch.point(a).unwrap(), sketch.point(b).unwrap(),
        [Some(c), None, None], None).unwrap();
    sketch.offsets.push(OffsetChain {
        sources: vec![(source, true)], outputs: vec![sketch.curves[output].id.clone()], distance: -0.2, closed: false, topology: None,
    });
    sketch.refresh_offsets().unwrap();
    resize(&mut sketch, [1., 2., 2., 2.]);
    let before = sketch.clone();
    let error = sketch.refresh_offsets().unwrap_err();
    assert!(error.to_string().contains("dependent association"));
    assert!(sketch == before);
    format!(r#"{{"name":"dependent-offset-prevents-arc-retirement","accepted":false,"stages":[{}]}}"#, stage(&sketch))
}

fn disappears() -> String {
    let (mut sketch, sources) = rounded([1.; 4]);
    sketch.add_convex_offset(sources, 1.4).unwrap();
    sketch.offsets[0].distance = 40.;
    let before = sketch.clone();
    assert!(sketch.refresh_offsets().is_err());
    assert!(sketch == before);
    format!(r#"{{"name":"refuses-an-inset-with-no-material-region","accepted":false,"stages":[{}]}}"#, stage(&sketch))
}

fn main() {
    println!("[{},{},{},{},{},{},{},{}]", life_cycle(), clockwise_exact(), selectively_retire(false), selectively_retire(true),
        translated(), detach(), has_dependent(), disappears());
}
