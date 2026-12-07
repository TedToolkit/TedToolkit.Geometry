use solidcore_record::brep::{
    Brep, Curve, Curve2, Edge, EdgeUseRef, Frame, Loop, OrientedFace, Region, Shell, Surface, Vertex, VERSION,
};
use solidcore_record::Vec3;
use solidcore_tess::{MeshSpec, MeshTolerance, WeldedMesh, mesh, plan};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, radius, height, chord, angle) in [
        ("cylinder-chord", 3., 5., 0.01, None),
        ("cylinder-angle", 3., 5., 0.25, Some(5_f64.to_radians())),
        ("cylinder-floor", 0.05, 80., 0.1, Some(30_f64.to_radians())),
    ] {
        let (body, _) = solidcore_ops::make_cylinder([0.; 3], radius, height)?.to_record()?;
        let (planned, stats) = plan(&body, &MeshTolerance { chord, angle }, height.max(radius * 2.))?;
        ensure_edges(&stats)?;
        let Some((edge, _)) = body.edges.iter().enumerate().find(|(_, edge)| matches!(edge.curve, Curve::Line { .. }))
            else { return Err(format!("No cylinder seam in {name}").into()) };
        emit_nodes(name, &planned, edge);
    }

    for (name, lift) in [("flat-spline", 0.), ("bent-spline", 0.5)] {
        let body = joined_sheets(lift);
        body.validate()?;
        let (planned, stats) = plan(&body, &MeshTolerance::chord(0.007), 10.)?;
        ensure_edges(&stats)?;
        emit(name, &planned.edges.iter().map(|nodes| nodes.len() as f64).collect::<Vec<_>>());
        emit_nodes(&format!("{name}-shared"), &planned, 0);
    }

    let body = wire_extent();
    body.validate()?;
    let (planned, stats) = plan(&body, &MeshTolerance::chord(0.15), 1000.)?;
    ensure_edges(&stats)?;
    emit("wire-extent", &planned.edges.iter().map(|nodes| nodes.len() as f64).collect::<Vec<_>>());
    observe_local_box()?;
    observe_local_wires()?;
    Ok(())
}

fn observe_local_box() -> Result<(), Box<dyn Error>> {
    let (body, _) = solidcore_ops::make_box([0.; 3], [20., 10., 5.])?.to_record()?;
    let spec = MeshSpec { chord: 0.01, size: Some(2.), min_angle: 25. };
    let distance = |p: Vec3| (p.x - 10.).hypot(p.y - 5.).hypot(p.z - 5.);
    let field = |p: Vec3| if distance(p) < 3. { 1. } else { f64::INFINITY };
    let mut region = Vec::new();
    for (key, size_at) in [("local-box-uniform", None), ("local-box-sized", Some(&field as &(dyn Fn(Vec3) -> f64 + Sync)))] {
        let (plan, stats) = mesh(&body, &spec, 525f64.sqrt(), size_at)?;
        ensure_edges(&stats)?;
        if !stats.over_tolerance.is_empty() {
            return Err(format!("Local sizing exceeded the chord tolerance: {:?}", stats.over_tolerance).into());
        }
        let (welded, refused) = plan.welded()?;
        if !refused.is_empty() {
            return Err(format!("Could not evaluate the local size field box: {refused:?}").into());
        }
        super::measure_mesh(key, &welded);
        region.extend(measure_region(&welded, distance));
    }
    emit("local-box-region", &region);
    Ok(())
}

fn measure_region(mesh: &WeldedMesh, distance: impl Fn(Vec3) -> f64) -> [f64; 2] {
    let mut count = 0.;
    let mut longest = 0.0_f64;
    for t in &mesh.triangles {
        let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
        if distance((a + b + c) / 3.) < 2.5 {
            count += 1.;
        }
        for (start, end) in [(a, b), (b, c), (c, a)] {
            if distance((start + end) * 0.5) < 2.5 {
                let d = start - end;
                longest = longest.max(d.x.hypot(d.y).hypot(d.z));
            }
        }
    }
    [count, longest]
}

fn observe_local_wires() -> Result<(), Box<dyn Error>> {
    let points = [[0., 0., 0.], [8., 0., 0.], [4., 0., 3.], [0., 4., 3.]];
    let edge = |curve, interval, vertices| Edge { curve, interval, vertices, nurbs: None, tolerance: 1e-7, uses: vec![] };
    let weight = std::f64::consts::FRAC_1_SQRT_2;
    let mut arc = edge(Curve::Circle {
        frame: Frame { origin: [0., 0., 3.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }, radius: 4.,
    }, [0., 1.], [2, 3]);
    arc.nurbs = Some(Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[4., 0., 3., 1.], [4. * weight, 4. * weight, 3. * weight, weight], [0., 4., 3., 1.]],
    });
    let body = Brep {
        version: VERSION, tolerance: 1e-7,
        regions: vec![Region { shells: vec![0, 1], void: false }],
        shells: vec![Shell::Wire { edges: vec![0] }, Shell::Wire { edges: vec![1] }],
        vertices: points.map(|point| Vertex { point, tolerance: 1e-7 }).into(),
        edges: vec![edge(Curve::Line { start: points[0], end: points[1] }, [0., 1.], [0, 1]), arc],
        faces: vec![],
    };
    body.validate()?;
    let field = |p: Vec3| if p.x < 3.5 { 0.6 } else { f64::NAN };
    let (plan, stats) = mesh(&body, &MeshSpec::chord(0.2), 10., Some(&field))?;
    ensure_edges(&stats)?;
    emit_nodes("local-wire-line", &plan, 0);
    emit_nodes("local-wire-arc", &plan, 1);
    Ok(())
}

fn joined_sheets(lift: f64) -> Brep {
    let xyz = [[-2., -1.5, lift], [2., -1.5, -lift], [2., 1.5, lift], [-2., 1.5, -lift]];
    let uv = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
    let domain = [[0., 1.], [0., 1.]];
    let knots = vec![0., 0., 1., 1.];
    let spline = Surface::Spline {
        u_knots: knots.clone(), v_knots: knots.clone(),
        points: vec![vec![xyz[0], xyz[3]], vec![xyz[1], xyz[2]]],
    };
    let mut body = super::planar_sheet(spline, domain, uv, xyz);
    let lower = [xyz[1], xyz[0], [-2., -4.5, lift], [2., -4.5, -lift]];
    let plane = Surface::Plane {
        origin: lower[0], u_axis: [-4., 0., 2. * lift], v_axis: [0., -3., 0.],
    };
    let mut neighbor = super::planar_sheet(plane, domain, uv, lower);
    let Loop::Edges { edges: trims } = &mut neighbor.faces[0].loops[0] else { unreachable!() };
    trims[0].forward = false;
    trims[0].pcurve = Curve2::Spline { knots, points: vec![uv[1], uv[0]] };
    body.edges[0].uses.push(EdgeUseRef { face: 1, r#loop: 0, position: 0, upper: true });
    let ids = [1, 0, 4, 5];
    for (index, mut edge) in neighbor.edges.into_iter().enumerate().skip(1) {
        trims[index].edge = body.edges.len() as u32;
        edge.vertices = edge.vertices.map(|vertex| ids[vertex as usize]);
        edge.uses[0].face = 1;
        body.edges.push(edge);
    }
    body.faces.push(neighbor.faces.remove(0));
    body.vertices.extend(neighbor.vertices.into_iter().skip(2));
    let Shell::Faces { faces, .. } = &mut body.shells[0] else { unreachable!() };
    faces.push(OrientedFace { face: 1, forward: true });
    body
}

fn wire_extent() -> Brep {
    let points = [[500., 0., 0.], [500., 0., 0.2]];
    let edge = |curve, interval, vertices| Edge { curve, interval, vertices, nurbs: None, tolerance: 1e-7, uses: vec![] };
    let mut rim = edge(Curve::Circle {
        frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] },
        radius: 500.,
    }, [0., 4.], [0, 0]);
    let weight = std::f64::consts::FRAC_1_SQRT_2;
    let mid = 500. * weight;
    rim.nurbs = Some(Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 2., 2., 3., 3., 4., 4., 4.],
        homogeneous: vec![
            [500., 0., 0., 1.], [mid, mid, 0., weight], [0., 500., 0., 1.], [-mid, mid, 0., weight],
            [-500., 0., 0., 1.], [-mid, -mid, 0., weight], [0., -500., 0., 1.], [mid, -mid, 0., weight],
            [500., 0., 0., 1.],
        ],
    });
    Brep {
        version: VERSION,
        tolerance: 1e-7,
        regions: vec![Region { shells: vec![0, 1], void: false }],
        shells: vec![Shell::Wire { edges: vec![0] }, Shell::Wire { edges: vec![1] }],
        vertices: points.map(|point| Vertex { point, tolerance: 1e-7 }).into(),
        edges: vec![
            rim,
            edge(Curve::Line { start: points[0], end: points[1] }, [0., 1.], [0, 1]),
        ],
        faces: vec![],
    }
}

fn ensure_edges(stats: &solidcore_tess::PlanStats) -> Result<(), Box<dyn Error>> {
    if !stats.unmeshed.is_empty() || !stats.edges_capped.is_empty() || !stats.unsampled_edges.is_empty() {
        return Err(format!("Could not plan all edge samples: {stats:?}").into());
    }
    Ok(())
}

fn emit_nodes(key: &str, plan: &solidcore_tess::TessPlan, edge: usize) {
    emit(key, &plan.edges[edge].iter().flat_map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>());
}

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
