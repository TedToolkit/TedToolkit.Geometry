use solidcore_record::brep::{
    Brep, Curve, Curve2, Edge, EdgeUseRef, Face, Frame, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, Vertex, VERSION,
};
use solidcore_tess::{MeshSpec, MeshTolerance, WeldedMesh, mesh, plan};
use std::{error::Error, ops::Range};

pub fn run() -> Result<(), Box<dyn Error>> {
    let saddle = from_loops(
        Surface::Spline {
            u_knots: vec![0., 0., 1., 1.], v_knots: vec![0., 0., 1., 1.],
            points: vec![vec![[0., 0., 0.], [0., 3., 0.]], vec![[4., 0., 0.], [4., 3., 2.]]],
        },
        &[[0., 0.], [1., 0.], [1., 1.], [0., 1.], [0.25, 0.25], [0.25, 0.75], [0.75, 0.75], [0.75, 0.25]],
        &[0..4, 4..8],
        |u, v| [4. * u, 3. * v, 2. * u * v],
    );
    let saddle_mesh = observe("saddle", &saddle, 0.02, 6.)?;
    println!("saddle-deviation\t{:.17e}", deviation(&saddle_mesh, |x, y| x * y / 6.));

    let z = |u: f64| 12. * u * (1. - u) * (1. - 2. * u);
    let knots = vec![0., 0., 0., 0., 1., 1., 1., 1.];
    let mut bend = from_loops(
        Surface::Spline {
            u_knots: knots.clone(), v_knots: vec![0., 0., 1., 1.],
            points: [0., 4., -4., 0.].into_iter().enumerate()
                .map(|(i, z)| vec![[10. * i as f64, 0., z], [10. * i as f64, 10., z]]).collect(),
        },
        &[[0., 0.], [1., 0.], [1., 1.]],
        &[0..3],
        |u, v| [30. * u, 10. * v, z(u)],
    );
    bend.edges[0].curve = Curve::Spline {
        knots: knots.clone(), points: vec![[0., 0., 0.], [10., 0., 4.], [20., 0., -4.], [30., 0., 0.]],
    };
    bend.edges[2].curve = Curve::Spline {
        knots, points: vec![[30., 10., 0.], [20., 20. / 3., -4.], [10., 10. / 3., 4.], [0., 0., 0.]],
    };
    let bend_mesh = observe("inflection", &bend, 0.5, 35.)?;
    println!("inflection-deviation\t{:.17e}", deviation(&bend_mesh, |x, _| z(x / 30.)));

    let (cylinder, _) = solidcore_ops::make_cylinder([0.; 3], 3., 5.)?.to_record()?;
    observe("cylinder", &cylinder, 0.01, 10.)?;
    let (torus, _) = solidcore_ops::make_torus([0.; 3], 6., 1.5)?.to_record()?;
    observe("torus", &torus, 0.035, 15.)?;
    observe_lattice("lattice", 0., 32.)?;
    observe_lattice("skew-lattice", 24., 40.)?;
    let (cube, _) = solidcore_ops::make_box([0.; 3], [20., 10., 5.])?.to_record()?;
    observe_shape("box-shape", &cube, 0.01, 2., 25., 525f64.sqrt())?;
    let (slim_box, _) = solidcore_ops::make_box([0.; 3], [4., 1., 1.])?.to_record()?;
    observe_shape("split-box", &slim_box, 0.01, 100., 25., 18f64.sqrt())?;
    let (cylinder_shape, _) = solidcore_ops::make_cylinder([0.; 3], 10., 20.)?.to_record()?;
    let cylinder_mesh = observe_shape("cylinder-shape", &cylinder_shape, 0.01, 2., 25., 1200f64.sqrt())?;
    let wall = cylinder_shape.faces.iter().position(|face| matches!(face.surface, Surface::Cylinder { .. }))
        .ok_or("The cylinder has no wall")? as u32;
    let (minimum, longest) = quality(&cylinder_mesh, Some(wall));
    println!("cylinder-shape-wall\t{minimum:.17e}\t{longest:.17e}");
    let sphere = solidcore_ops::make_sphere([0.; 3], 10.)?.to_record()?.0;
    let sphere_mesh = observe_shape("sphere-poles", &sphere, 0.01, 2., 25., 1200f64.sqrt())?;
    observe_pole("sphere-south-fan", &sphere_mesh, -10.)?;
    observe_pole("sphere-north-fan", &sphere_mesh, 10.)?;
    let cone = solidcore_ops::make_cone([0.; 3], 3., 0., 5.)?.to_record()?.0;
    let cone_mesh = observe_shape("cone-pole", &cone, 0.025, 1.5, 25., 97f64.sqrt())?;
    observe_pole("cone-tip-fan", &cone_mesh, 5.)?;
    let oblique = from_loops(
        Surface::Plane { origin: [0.; 3], u_axis: [3., 0., 0.], v_axis: [-1., 2., 0.] },
        &[[0., 0.], [1., 0.], [1., 1.], [0., 1.]], &[0..4], |u, v| [3. * u - v, 2. * v, 0.],
    );
    observe_shape("oblique-shape", &oblique, 0.01, 10., 2., 5.)?;
    let oblique_refined = from_loops(
        Surface::Plane { origin: [0.; 3], u_axis: [10., 0., 0.], v_axis: [6., 8., 0.] },
        &[[0., 0.], [1., 0.], [1., 1.], [0., 1.]], &[0..4], |u, v| [10. * u + 6. * v, 8. * v, 0.],
    );
    observe_shape("oblique-refined", &oblique_refined, 0.05, 1., 25., 18.)?;
    observe_crossing_chords()?;
    observe_boundary_touch()?;
    observe_periodic_cut()?;
    observe_retraced_poles()?;
    observe_periodic_holes()?;
    observe_thin_loop()?;
    Ok(())
}

fn observe_thin_loop() -> Result<(), Box<dyn Error>> {
    let mut sheet = from_loops(
        Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] },
        &[[-2., 0.], [2., 0.]], &[0..2], |u, v| [u, v, 0.],
    );
    sheet.faces[0].domain = [[-2., 2.], [-0.04, 0.04]];
    let Loop::Edges { edges } = &mut sheet.faces[0].loops[0] else { unreachable!() };
    for (i, (a, b, h)) in [(-2., 2., -0.04), (2., -2., 0.04)].into_iter().enumerate() {
        let knots = vec![0., 0., 0., 1., 1., 1.];
        sheet.edges[i].curve = Curve::Spline { knots: knots.clone(), points: vec![[a, 0., 0.], [0., h, 0.], [b, 0., 0.]] };
        edges[i].pcurve = Curve2::Spline { knots, points: vec![[a, 0.], [0., h], [b, 0.]] };
    }
    observe("thin-lens", &sheet, 0.1, 4.01)?;
    Ok(())
}

fn observe_periodic_holes() -> Result<(), Box<dyn Error>> {
    let (mut body, _) = solidcore_ops::make_cylinder([0.; 3], 3., 5.)?.to_record()?;
    let wall = body.faces.into_iter().find(|f| matches!(f.surface, Surface::Cylinder { .. })).ok_or("missing wall")?;
    body.faces = vec![wall];
    body.regions = vec![Region { shells: vec![0], void: false }];
    body.shells = vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }];
    let [[start, end], [low, high]] = body.faces[0].domain;
    let period = end - start;
    let (u0, u1) = (start + period / 4., start + period / 2.);
    let (v0, v1) = (low + (high - low) / 5., low + 3. * (high - low) / 5.);
    let vertex = body.vertices.len() as u32;
    let points = [[0., 3., 1.], [0., 3., 3.], [-3., 0., 3.], [-3., 0., 1.]];
    body.vertices.extend(points.map(|point| Vertex { point, tolerance: 1e-7 }));
    let first_edge = body.edges.len() as u32;
    let mut hole = Vec::new();
    let uv = [[u0, v0], [u0, v1], [u1, v1], [u1, v0]];
    for (i, (a, b, forward, is_arc)) in [(0, 1, true, false), (1, 2, true, true), (2, 3, true, false), (0, 3, false, true)].into_iter().enumerate() {
        let (curve, nurbs, interval) = if is_arc {
            let circle = Curve::Circle {
                frame: Frame { origin: [0., 0., points[a][2]], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }, radius: 3.,
            };
            let eval = solidcore_convert::curve(&circle)?;
            let (form, range) = solidcore::eval::form::curve(&eval, [std::f64::consts::FRAC_PI_2, std::f64::consts::PI])
                .ok_or("missing hole arc form")?;
            (circle, Some(solidcore_convert::record_curve(form)?), range)
        } else {
            (Curve::Line { start: points[a], end: points[b] }, None, [0., 1.])
        };
        let [lo, hi] = interval;
        body.edges.push(Edge { curve, nurbs, interval, vertices: [vertex + a as u32, vertex + b as u32], tolerance: 1e-7, uses: vec![] });
        hole.push(OrientedEdge { edge: first_edge + i as u32, forward,
            pcurve: Curve2::Spline { knots: vec![lo, lo, hi, hi], points: vec![uv[a], uv[b]] } });
    }
    body.faces[0].loops.push(Loop::Edges { edges: hole });
    for edge in &mut body.edges { edge.uses.clear(); }
    for (loop_index, lp) in body.faces[0].loops.iter().enumerate() {
        let Loop::Edges { edges } = lp else { continue };
        for (position, e) in edges.iter().enumerate() {
            body.edges[e.edge as usize].uses.push(EdgeUseRef { face: 0, r#loop: loop_index as u32,
                position: position as u32, upper: !e.forward });
        }
    }
    observe_shape("periodic-hole-base", &body, 0.02, 1.25, 4., 61f64.sqrt())?;
    let Loop::Edges { edges } = body.faces[0].loops.last_mut().ok_or("missing hole")? else { return Err("expected a hole".into()) };
    for e in edges {
        let Curve2::Spline { points, .. } = &mut e.pcurve else { unreachable!() };
        for p in points { p[0] += 2. * period; }
    }
    observe_shape("periodic-hole-shifted", &body, 0.02, 1.25, 4., 61f64.sqrt())?;
    Ok(())
}

fn observe_retraced_poles() -> Result<(), Box<dyn Error>> {
    let (mut sphere, _) = solidcore_ops::make_sphere([0.; 3], 10.)?.to_record()?;
    for face in &mut sphere.faces {
        for lp in &mut face.loops {
            let Loop::Edges { edges } = lp else { continue };
            let mut first = std::collections::BTreeMap::new();
            for e in edges {
                e.pcurve = first.entry(e.edge).or_insert_with(|| e.pcurve.clone()).clone();
            }
        }
    }
    observe_shape("retraced-sphere", &sphere, 0.01, 2., 25., 1200f64.sqrt())?;

    let frame = Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let meridian = Frame { y_axis: [0., 0., 1.], ..frame.clone() };
    let (tau, half_pi) = (std::f64::consts::TAU, std::f64::consts::FRAC_PI_2);
    let surface = Surface::Sphere { frame: frame.clone(), radius: 10. };
    let (nurbs, domain) = solidcore::eval::form::surface(&solidcore_convert::surface(&surface)?, [[0., tau], [0., half_pi]])
        .ok_or("missing hemisphere form")?;
    let rim_curve = Curve::Circle { frame, radius: 10. };
    let seam_curve = Curve::Circle { frame: meridian, radius: 10. };
    let (rim_form, rim_interval) = solidcore::eval::form::curve(&solidcore_convert::curve(&rim_curve)?, [0., tau]).ok_or("missing rim form")?;
    let (seam_form, seam_interval) = solidcore::eval::form::curve(&solidcore_convert::curve(&seam_curve)?, [0., half_pi]).ok_or("missing meridian form")?;
    let rim = Edge {
        curve: rim_curve, nurbs: Some(solidcore_convert::record_curve(rim_form)?), interval: rim_interval,
        vertices: [0, 0], tolerance: 1e-7, uses: vec![EdgeUseRef { face: 0, r#loop: 0, position: 0, upper: false }],
    };
    let seam = Edge {
        curve: seam_curve, nurbs: Some(solidcore_convert::record_curve(seam_form)?), interval: seam_interval,
        vertices: [0, 1], tolerance: 1e-7, uses: vec![
            EdgeUseRef { face: 0, r#loop: 0, position: 1, upper: false },
            EdgeUseRef { face: 0, r#loop: 0, position: 2, upper: true }],
    };
    let [[u0, u1], [v0, v1]] = domain;
    let line = |[a, b]: [f64; 2], p| Curve2::Spline { knots: vec![a, a, b, b], points: vec![[u0, v0], p] };
    let sheet = Brep {
        version: VERSION, tolerance: 1e-7,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        vertices: vec![Vertex { point: [10., 0., 0.], tolerance: 1e-7 }, Vertex { point: [0., 0., 10.], tolerance: 1e-7 }],
        edges: vec![rim, seam],
        faces: vec![Face { surface, nurbs: Some(solidcore_convert::record_surface(nurbs)?), domain,
            loops: vec![Loop::Edges { edges: vec![
                OrientedEdge { edge: 0, forward: true, pcurve: line(rim_interval, [u1, v0]) },
                OrientedEdge { edge: 1, forward: true, pcurve: line(seam_interval, [u0, v1]) },
                OrientedEdge { edge: 1, forward: false, pcurve: line(seam_interval, [u0, v1]) },
            ] }] }],
    };
    observe_shape("retraced-hemisphere", &sheet, 0.02, 2., 25., 30.)?;
    Ok(())
}

fn observe_periodic_cut() -> Result<(), Box<dyn Error>> {
    let (mut body, _) = solidcore_ops::make_cylinder([0.; 3], 3., 5.)?.to_record()?;
    let wall = body.faces.iter().position(|f| matches!(f.surface, Surface::Cylinder { .. })).ok_or("missing wall")?;
    let seam = body.edges.iter().position(|e| matches!(e.curve, Curve::Line { .. })).ok_or("missing seam")?;
    body.edges.remove(seam);
    let [Loop::Edges { edges: wall_edges }] = body.faces[wall].loops.as_mut_slice() else { return Err("unexpected cylinder wall loops".into()) };
    body.faces[wall].loops = wall_edges.iter().filter(|e| e.edge as usize != seam)
        .map(|e| Loop::Edges { edges: vec![e.clone()] }).collect();
    for e in &mut body.edges { e.uses.clear(); }
    for (f, face) in body.faces.iter_mut().enumerate() {
        for (l, lp) in face.loops.iter_mut().enumerate() {
            let Loop::Edges { edges } = lp else { continue };
            for (position, e) in edges.iter_mut().enumerate() {
                if e.edge as usize > seam { e.edge -= 1; }
                body.edges[e.edge as usize].uses.push(EdgeUseRef {
                    face: f as u32, r#loop: l as u32, position: position as u32, upper: !e.forward,
                });
            }
        }
    }
    body.validate()?;
    let (plan, stats) = mesh(&body, &MeshSpec { chord: 0.018, size: Some(1.25), min_angle: 4. }, 61f64.sqrt(), None)?;
    let (welded, refused) = plan.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Could not cut the periodic cylinder: {stats:?}, {refused:?}").into());
    }
    super::measure_mesh("periodic-cut", &welded);
    Ok(())
}

fn observe_boundary_touch() -> Result<(), Box<dyn Error>> {
    let x = 1. / 64.;
    let mut sheet = from_loops(
        Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] },
        &[[0., 0.], [4., 0.], [4., 3.], [0., 3.], [x, 0.], [x - 0.01, 0.2], [x, 0.4], [x + 0.01, 0.2]],
        &[0..4, 4..8], |u, v| [u, v, 0.],
    );
    sheet.faces[0].domain = [[0., 4.], [0., 3.]];
    let knots = [vec![0.; 5], vec![1.; 5]].concat();
    let mut controls = vec![[0.; 3]; 5];
    controls[4] = [4., 0., 0.];
    let uv = controls.iter().map(|p| [p[0], p[1]]).collect();
    sheet.edges[0].curve = Curve::Spline { knots: knots.clone(), points: controls };
    let Loop::Edges { edges } = &mut sheet.faces[0].loops[0] else { unreachable!() };
    edges[0].pcurve = Curve2::Spline { knots, points: uv };
    sheet.validate()?;
    let (planned, stats) = plan(&sheet, &MeshTolerance::chord(0.1), 5.)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Could not repair touching chords: {stats:?}, {refused:?}").into());
    }
    super::measure_mesh("touching-chords-sheet", &mesh);
    let Some(contact) = planned.edges[0].iter().position(|p| p.x == x && p.y == 0. && p.z == 0.) else {
        return Err("The touching vertex did not become an outer edge sample".into());
    };
    println!("touching-chords-anchor\t{}\t{contact}\t{x:.17e}", planned.edges[0].len());
    Ok(())
}

fn observe_crossing_chords() -> Result<(), Box<dyn Error>> {
    let mut sheet = from_loops(
        Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] },
        &[[0., 0.], [4., 0.], [4., 3.], [0., 3.], [1.5, -0.4], [1.5, 0.4], [2.5, 0.4], [2.5, -0.4]],
        &[0..4, 4..8], |u, v| [u, v, 0.],
    );
    sheet.faces[0].domain = [[0., 4.], [-2., 3.]];
    let knots = vec![0., 0., 0., 1., 1., 1.];
    sheet.edges[0].curve = Curve::Spline { knots: knots.clone(), points: vec![[0., 0., 0.], [2., -1.5, 0.], [4., 0., 0.]] };
    let Loop::Edges { edges } = &mut sheet.faces[0].loops[0] else { unreachable!() };
    edges[0].pcurve = Curve2::Spline { knots, points: vec![[0., 0.], [2., -1.5], [4., 0.]] };
    sheet.validate()?;
    let (planned, stats) = plan(&sheet, &MeshTolerance::chord(1.05), 10.)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Could not mesh crossing chords: {stats:?}, {refused:?}").into());
    }
    super::measure_mesh("crossing-chords-sheet", &mesh);
    print!("crossing-chords-arc");
    for p in &planned.edges[0] {
        print!("\t{:.17e}\t{:.17e}", p.x, p.y);
    }
    println!();
    Ok(())
}

fn observe_shape(key: &str, body: &Brep, chord: f64, side: f64, angle: f64, extent: f64) -> Result<WeldedMesh, Box<dyn Error>> {
    body.validate()?;
    let (plan, stats) = mesh(body, &MeshSpec { chord, size: Some(side), min_angle: angle }, extent, None)?;
    let (welded, refused) = plan.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Could not shape {key}: {stats:?}, {refused:?}").into());
    }
    super::measure_mesh(key, &welded);
    let (minimum, longest) = quality(&welded, None);
    println!("{key}-quality\t{minimum:.17e}\t{longest:.17e}\t{}", stats.unshaped.len());
    Ok(welded)
}

fn quality(welded: &WeldedMesh, face: Option<u32>) -> (f64, f64) {
    let mut minimum = std::f64::consts::PI;
    let mut longest = 0.0_f64;
    for (t, owner) in welded.triangles.iter().zip(&welded.tri_face) {
        if face.is_some_and(|face| face != *owner) {
            continue;
        }
        let corners = t.map(|i| solidcore_convert::vec3(welded.positions[i as usize]));
        for k in 0..3 {
            let a = corners[(k + 1) % 3] - corners[k];
            let b = corners[(k + 2) % 3] - corners[k];
            let normal = a.cross(b);
            minimum = minimum.min(normal.dot(normal).sqrt().atan2(a.dot(b)));
            longest = longest.max(a.dot(a).sqrt());
        }
    }
    (minimum, longest)
}

fn observe_pole(key: &str, mesh: &WeldedMesh, z: f64) -> Result<(), Box<dyn Error>> {
    let pole = mesh.positions.iter().position(|p| p.x.hypot(p.y) <= 1e-10 && (p.z - z).abs() <= 1e-10)
        .ok_or("A pole was missing from the welded mesh")? as u32;
    let point = solidcore_convert::vec3(mesh.positions[pole as usize]);
    let mut count = 0;
    let mut minimum = std::f64::consts::PI;
    let mut maximum = 0.0_f64;
    for triangle in mesh.triangles.iter().filter(|t| t.contains(&pole)) {
        let mut rays = triangle.iter().filter(|&&i| i != pole).map(|&i| solidcore_convert::vec3(mesh.positions[i as usize]) - point);
        let a = rays.next().ok_or("A pole triangle lacks a first ray")?;
        let b = rays.next().ok_or("A pole triangle lacks a second ray")?;
        let normal = a.cross(b);
        let turn = normal.dot(normal).sqrt().atan2(a.dot(b));
        minimum = minimum.min(turn);
        maximum = maximum.max(turn);
        count += 1;
    }
    println!("{key}\t{count}\t{minimum:.17e}\t{maximum:.17e}");
    Ok(())
}

fn observe_lattice(key: &str, cross: f64, speed_v: f64) -> Result<(), Box<dyn Error>> {
    let uv = [[0., 0.], [10., 0.], [10., 10.], [0., 10.], [4., 4.], [4., 6.], [6., 6.], [6., 4.]]
        .map(|[x, y]| [x / 16., y / speed_v]);
    let sheet = from_loops(Surface::Plane { origin: [0.; 3], u_axis: [16., 0., 0.], v_axis: [cross, 32., 0.] },
        &uv, &[0..4, 4..8], |u, v| [16. * u + cross * v, 32. * v, 0.]);
    sheet.validate()?;
    let (plan, stats) = mesh(&sheet, &MeshSpec { chord: 0.05, size: Some(1.), min_angle: 0.1 }, 15., None)?;
    let (welded, refused) = plan.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Could not mesh the lattice sheet: {stats:?}, {refused:?}").into());
    }
    super::measure_mesh(&format!("{key}-sheet"), &welded);
    let face = &plan.faces[0];
    let pitch = 3f64.sqrt() * 0.5;
    print!("{key}-sites");
    for &[u, v] in &face.uv[face.fixed.len()..] {
        let (x, y) = (16. * u, speed_v * v);
        let row = (y / pitch).round();
        let column = x - 0.5 * (row % 2.);
        if (row * pitch - y).abs() < 1e-12 && (column - column.round()).abs() < 1e-12 {
            print!("\t{x:.17e}\t{y:.17e}");
        }
    }
    println!();
    Ok(())
}

fn from_loops(surface: Surface, uv: &[[f64; 2]], rings: &[Range<usize>], evaluate: impl Fn(f64, f64) -> [f64; 3]) -> Brep {
    let xyz: Vec<[f64; 3]> = uv.iter().map(|&[u, v]| evaluate(u, v)).collect();
    let mut edges = Vec::new();
    let mut loops = Vec::new();
    for (ring, indices) in rings.iter().enumerate() {
        let mut trims = Vec::new();
        for (position, a) in indices.clone().enumerate() {
            let b = if a + 1 == indices.end { indices.start } else { a + 1 };
            trims.push(OrientedEdge { edge: edges.len() as u32, forward: true,
                pcurve: Curve2::Spline { knots: vec![0., 0., 1., 1.], points: vec![uv[a], uv[b]] } });
            edges.push(Edge {
                curve: Curve::Line { start: xyz[a], end: xyz[b] }, nurbs: None, interval: [0., 1.],
                vertices: [a as u32, b as u32], tolerance: 1e-7,
                uses: vec![EdgeUseRef { face: 0, r#loop: ring as u32, position: position as u32, upper: false }],
            });
        }
        loops.push(Loop::Edges { edges: trims });
    }
    Brep {
        version: VERSION, tolerance: 1e-7,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }], wires: vec![] }],
        vertices: xyz.into_iter().map(|point| Vertex { point, tolerance: 1e-7 }).collect(),
        edges,
        faces: vec![Face { surface, nurbs: None, domain: [[0., 1.], [0., 1.]], loops }],
    }
}

fn observe(key: &str, body: &Brep, chord: f64, size: f64) -> Result<WeldedMesh, Box<dyn Error>> {
    body.validate()?;
    let (plan, stats) = plan(body, &MeshTolerance::chord(chord), size)?;
    let (mesh, refused) = plan.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Could not mesh {key}: {stats:?}, {refused:?}").into());
    }
    super::measure_mesh(key, &mesh);
    Ok(mesh)
}

fn deviation(mesh: &WeldedMesh, height: impl Fn(f64, f64) -> f64) -> f64 {
    let mut worst = 0.0_f64;
    for &triangle in &mesh.triangles {
        let [a, b, c] = triangle.map(|index| mesh.positions[index as usize]);
        for p in [(a + b + c) / 3., (a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5] {
            worst = worst.max((height(p.x, p.y) - p.z).abs());
        }
    }
    worst
}
