use solidcore_step::{
    geom::{Associated, Curve, Surface},
    p21,
    read::{Reader, Units},
    topology::read_solid,
    units,
};
use solidcore::eval::CurveEval;
use solidcore::mass::integrator::properties::brep_area;
use solidcore::Kernel;
use solidcore_convert::brep::to_kernel_body;
use solidcore_convert::curve;
use solidcore_record::brep::{Brep, Curve as BrepCurve, Edge, Loop, Region, Shell, Vertex, VERSION};
use solidcore_tess::{EdgeCap, MeshTolerance, plan};
use std::{
    error::Error,
    f64::consts::{FRAC_PI_2, PI},
};

pub fn run() -> Result<(), Box<dyn Error>> {
    let source = include_str!("../../Step/step_instances.stp");
    let exchange = p21::parse(source)?;
    let mut reader = Reader::new(&exchange, Units::default());
    let mut imperial = Reader::new(&exchange, units::context(&exchange, 120).units);

    for id in [21, 22, 23, 24] {
        let t = reader.transform(id)?;
        let mut values = t.origin.to_vec();
        for axis in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
            values.extend(t.vector(axis));
        }
        emit(&format!("transform-{id}"), &values);
    }
    for (id, samples) in [
        (30, [0., 0.37, FRAC_PI_2]),
        (31, [0., 0.37, 1.]),
        (32, [0., 0.37, FRAC_PI_2]),
        (33, [0., 0.37, FRAC_PI_2]),
        (34, [0., 0.37, 1.]),
        (35, [0., 1., 1.5]),
    ] {
        let curve = if id == 34 { imperial.curve(id)? } else { reader.curve(id)? };
        let written = super::step_exchange::written_curve(&curve)?;
        for (prefix, source) in [("", &curve), ("written-", &written)] {
            let mut values = Vec::new();
            for t in samples {
                values.push(t);
                values.extend(source.point(t).ok_or_else(|| format!("Curve #{id} at {t}"))?);
            }
            emit(&format!("{prefix}curve-{id}"), &values);
        }
        let Curve::Replica { transform, .. } = &*written else { return Err("Expected a curve replica".into()); };
        let mut definition = transform.origin.to_vec();
        for axis in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
            definition.extend(transform.vector(axis));
        }
        definition.push(transform.scale);
        emit(&format!("written-replica-{id}"), &definition);
    }
    for id in [40, 43] {
        let trim = if id == 40 { imperial.curve(id)? } else { reader.curve(id)? };
        let written = super::step_exchange::written_curve(&trim)?;
        let Curve::Trimmed { basis, .. } = &*written else { return Err("Expected a trimmed replica".into()); };
        if !matches!(&**basis, Curve::Replica { .. }) {
            return Err("The written trim lost its replica basis".into());
        }
        let mut values = Vec::new();
        for t in [1.5 * PI, 2.0 * PI, 2.5 * PI] {
            values.push(t);
            values.extend(written.point(t).ok_or("written replica arc sample")?);
        }
        emit(&format!("written-trimmed-replica-{id}"), &values);
    }

    for id in [50, 51, 52, 53, 54, 55, 58] {
        let surface = reader.surface(id)?;
        let written = super::step_exchange::written_surface(&surface)?;
        for (key, source) in [(format!("surface-{id}"), &surface), (format!("written-surface-{id}"), &written)] {
            let mut values = Vec::new();
            for [u, v] in [[0., 0.], [0.4, 0.9], [1., 2.6], [0.6, PI], [2.2, 4.1]] {
                values.extend([u, v]);
                values.extend(source.point(u, v).ok_or_else(|| format!("Surface #{id} at ({u},{v})"))?);
            }
            emit(&key, &values);
        }
        let data = match &*surface {
            Surface::Torus { major_radius, minor_radius, .. } => [*major_radius, *minor_radius, -1.],
            Surface::DegenerateTorus { major_radius, minor_radius, select_outer, .. } =>
                [*major_radius, *minor_radius, f64::from(*select_outer)],
            _ => return Err("Expected a torus.".into()),
        };
        emit(&format!("surface-data-{id}"), &data);
    }

    let errors = [36, 37, 38, 39, 56, 57].map(|id| f64::from(
        if id < 50 { reader.curve(id).is_err() } else { reader.surface(id).is_err() }
    ));
    emit("errors", &errors);

    let associated = imperial.curve(86)?;
    let Curve::SurfaceCurve { associated, .. } = &*associated else { return Err("Expected a surface curve.".into()) };
    let Some(Associated::Pcurve(pcurve)) = associated.first() else { return Err("Expected a pcurve.".into()) };
    let uv = pcurve.curve.point(0.5).ok_or("UV point")?;
    let point = pcurve.surface.point(uv[0], uv[1]).ok_or("Lift")?;
    emit("pcurve", &[uv[0], uv[1], point[0], point[1], point[2]]);

    let rectangle = imperial.surface(90)?;
    let Surface::RectangularTrimmed { u1, u2, v1, v2, .. } = &*rectangle else { return Err("Expected a rectangle.".into()) };
    emit("rectangle", &[*u1, *v1, *u2, *v2]);

    let plain = p21::parse(&source.replace("#205,#204,#31,.T.", "#205,#204,#249,.T."))?;
    let base = read_solid(&plain, 241, units::Context::default())?;
    let moved = read_solid(&exchange, 241, units::Context::default())?;
    let arc = read_solid(&exchange, 265, units::Context::default())?;
    let perforated = read_solid(&exchange, 326, units::Context::default())?;
    emit_edge("edge-210", &moved)?;
    emit_edge("edge-252", &arc)?;
    emit("edge-diagnostics", &[f64::from(base.brep == moved.brep),
        f64::from(moved.notes.iter().any(|note| note.contains("same_sense")))]);
    emit_sheet("face-233", &moved)?;
    emit_sheet("face-263", &arc)?;
    emit_sheet("face-324", &perforated)?;
    emit_adaptive_edges(&arc.brep)?;
    Ok(())
}

fn emit_adaptive_edges(arc: &Brep) -> Result<(), Box<dyn Error>> {
    for (key, tolerance) in [
        ("adaptive-arc-chord", MeshTolerance::chord(0.07)),
        ("adaptive-arc-angle", MeshTolerance { chord: 5., angle: Some(22_f64.to_radians()) }),
    ] {
        let (plan, stats) = plan(arc, &tolerance, 50.)?;
        if !stats.unmeshed.is_empty() || !stats.edges_capped.is_empty() {
            return Err(format!("Could not sample {key}: {stats:?}").into());
        }
        let Loop::Edges { edges } = &arc.faces[0].loops[0] else { return Err("Expected an edge loop.".into()) };
        let nodes = &plan.edges[edges[0].edge as usize];
        let coordinates: Vec<f64> = nodes.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
        emit(key, &coordinates);
    }

    let inflected = wire(vec![[0., 0., 0.], [1., 4., 0.], [2., -4., 0.], [3., 0., 0.]],
        vec![0., 0., 0., 0., 1., 1., 1., 1.]);
    let (plan, stats) = plan(&inflected, &MeshTolerance::chord(0.1), 5.)?;
    if !stats.unsampled_edges.is_empty() || !stats.edges_capped.is_empty() {
        return Err(format!("Could not sample the wire: {stats:?}").into());
    }
    let coordinates: Vec<f64> = plan.edges[0].iter().flat_map(|p| [p.x, p.y, p.z]).collect();
    emit("adaptive-inflection", &coordinates);

    let corner = wire(vec![[10., 0., 4.], [10., 2., 20.], [10., 6., 4.]], vec![0., 0., 1. / 3., 1., 1.]);
    let (plan, stats) = solidcore_tess::plan(&corner, &MeshTolerance::chord(0.01), 20.)?;
    let [cap] = stats.edges_capped.as_slice() else { return Err(format!("Expected a cap: {stats:?}").into()) };
    emit("adaptive-cap", &[plan.edges[0].len() as f64, f64::from(matches!(cap.cap, EdgeCap::Depth)),
        cap.sag, cap.excess]);
    Ok(())
}

fn wire(points: Vec<[f64; 3]>, knots: Vec<f64>) -> Brep {
    let endpoints = [points[0], points[points.len() - 1]];
    Brep {
        version: VERSION,
        tolerance: 1e-7,
        regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Wire { edges: vec![0] }],
        vertices: endpoints.map(|point| Vertex { point, tolerance: 1e-7 }).into(),
        edges: vec![Edge {
            curve: BrepCurve::Spline { points, knots }, nurbs: None, interval: [0., 1.], vertices: [0, 1],
            tolerance: 1e-7, uses: vec![],
        }],
        faces: vec![],
    }
}

fn emit_sheet(key: &str, solid: &solidcore_step::topology::Solid) -> Result<(), Box<dyn Error>> {
    solidcore_ops::record_check::validate(&solid.brep)?;
    let mut kernel = Kernel::default();
    let mut body = to_kernel_body(&mut kernel, &solid.brep, false)?;
    let area = brep_area(&kernel, &mut body, 1e-7).map_err(|error| format!("sheet area: {error:?}"))?;
    let brep = &solid.brep;
    emit(key, &[area, brep.vertices.len() as f64, brep.edges.len() as f64, brep.faces.len() as f64]);
    let (planned, stats) = plan(brep, &MeshTolerance::chord(0.005), 15.0)?;
    let (mesh, refused) = planned.welded()?;
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Unmeshed plane: {:?}, {refused:?}", stats.unmeshed).into());
    }
    super::measure_mesh(&format!("{key}-mesh"), &mesh);
    Ok(())
}

fn emit_edge(key: &str, solid: &solidcore_step::topology::Solid) -> Result<(), Box<dyn Error>> {
    let Loop::Edges { edges } = &solid.brep.faces[0].loops[0] else { return Err("Expected an edge loop.".into()) };
    let occurrence = &edges[0];
    let edge = &solid.brep.edges[occurrence.edge as usize];
    let source = curve(edge.parameters())?;
    let evaluator = CurveEval::new(&source)?;
    let [lo, hi] = edge.interval;
    let mut values = vec![f64::from(occurrence.forward)];
    for s in [0., 0.5, 1.] {
        let (point, tangent) = evaluator.derivs(lo + (hi - lo) * s).ok_or("Edge sample")?;
        values.push(s);
        values.extend([point.x, point.y, point.z, tangent.x * (hi - lo), tangent.y * (hi - lo), tangent.z * (hi - lo)]);
    }
    emit(key, &values);
    Ok(())
}

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
