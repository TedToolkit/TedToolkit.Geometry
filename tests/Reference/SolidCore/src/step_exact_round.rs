use solidcore::{Kernel, eval::SurfaceEval, mass::integrator::properties::{brep_area, brep_volume_default}};
use solidcore_convert::brep::to_kernel_body;
use solidcore_ops::{blend::{Blend, Corners, blend}, make_cylinder};
use solidcore_record::brep::{
    Brep, Surface,
    blend::{BlendDefinition, SupportRecord},
};
use solidcore_step::{p21, topology::read_solid, units, write::{GeomWriter, Writer, topology}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    solidcore_ops::session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    let mut rounded = None;
    for edge in 0..3 {
        let puck = make_cylinder([0.; 3], 10., 8.)?;
        if blend(&puck, Blend::Round, &[edge], &[2.5], &[], Corners::Filled).is_ok() {
            rounded = Some(puck.to_record()?.0);
            break;
        }
    }
    let mut record = rounded.ok_or("No rounded cylinder")?;
    let (index, definition) = record.faces.iter().enumerate().find_map(|(i, face)| {
        match &face.surface {
            Surface::Blend { definition } => match &**definition {
                BlendDefinition::ExactRound(round) => Some((i, round)),
                _ => None,
            },
            _ => None,
        }
    }).ok_or("No exact rim round")?;
    let inputs = definition.inputs;
    let leader_map = definition.leader_map;
    emit("definition", [
        definition.class as u8 as f64, definition.net_kind as u8 as f64, definition.radius, f64::from(definition.order),
        inputs.centre[0], inputs.centre[1], inputs.centre[2], inputs.tol, f64::from(inputs.ball_on_collapsed),
        f64::from(inputs.radii_can_change), leader_map.a, leader_map.b, f64::from(leader_map.along_v),
        inputs.uv[0][0], inputs.uv[0][1], inputs.offsets[0], inputs.uv[1][0], inputs.uv[1][1], inputs.offsets[1],
    ]);
    for (i, support) in definition.supports.iter().enumerate() {
        let SupportRecord::Nurbs { kind, form } = support else { return Err("Expected a spline support".into()); };
        let header = [*kind as u8 as f64, f64::from(form.u_degree), f64::from(form.v_degree),
            f64::from(form.u_count), f64::from(form.v_count), f64::from(form.weights.is_some())];
        emit(&format!("support-{i}"), header.into_iter().chain(form.u_knots.iter().copied())
            .chain(form.v_knots.iter().copied()).chain(form.points.iter().flatten().copied())
            .chain(form.weights.iter().flatten().copied()));
    }
    if let Some(leader) = &definition.leader {
        let header = [f64::from(leader.degree), leader.points.len() as f64, f64::from(leader.weights.is_some())];
        emit("leader", header.into_iter().chain(leader.knots.iter().copied())
            .chain(leader.points.iter().flatten().copied()).chain(leader.weights.iter().flatten().copied()));
    } else {
        emit("leader", [0.]);
    }

    let face = &record.faces[index];
    let form = face.nurbs.as_ref().ok_or("Expected an exact face form")?;
    let Surface::RationalSpline { u_knots, v_knots, homogeneous } = form else { return Err("Expected a rational form".into()); };
    let domain = face.domain;
    let header = [domain[0][0], domain[0][1], domain[1][0], domain[1][1],
        u_knots.len() as f64, v_knots.len() as f64, homogeneous.len() as f64, homogeneous[0].len() as f64];
    emit("form", header.into_iter().chain(u_knots.iter().copied()).chain(v_knots.iter().copied())
        .chain(homogeneous.iter().flatten().flatten().copied()));
    let eval_form = solidcore::eval::Surface::RationalSpline {
        u_knots: u_knots.clone(), v_knots: v_knots.clone(), homogeneous: homogeneous.clone(),
    };
    let eval = SurfaceEval::new(&eval_form)?;
    let mut jets = Vec::new();
    for (s, t) in [(0.03, 0.14), (0.17, 0.79), (0.50, 0.40), (0.72, 0.64), (0.97, 0.92)] {
        let (u, v) = (domain[0][0] + s * (domain[0][1] - domain[0][0]), domain[1][0] + t * (domain[1][1] - domain[1][0]));
        let (p, du, dv) = eval.derivs(u, v).ok_or("Expected face jets")?;
        jets.extend([u, v, p.x, p.y, p.z, du.x, du.y, du.z, dv.x, dv.y, dv.z]);
    }
    emit("jets", jets);
    step("exact-step", &record, index)?;
    let Some(Surface::RationalSpline { homogeneous, .. }) = &mut record.faces[index].nurbs else {
        return Err("Expected an editable rational form".into());
    };
    homogeneous[2][1][0] += 0.3;
    step("bent-step", &record, index)?;
    Ok(())
}

fn step(key: &str, record: &Brep, index: usize) -> Result<(), Box<dyn Error>> {
    let mut writer = Writer::new();
    let written = topology::brep(&mut GeomWriter::new(&mut writer), record, key)?;
    let exchange = p21::parse(&writer.file("round.stp", "AUTOMOTIVE_DESIGN"))?;
    let face = exchange.entities.get(written.faces.get(index).ok_or("Expected a face ID")?).ok_or("Expected a face entity")?;
    let id = face.params()[2].as_ref_id().ok_or("Expected the face support")?;
    let support = exchange.entities.get(&id).ok_or("Expected a surface entity")?;
    let torus = support.name() == "TOROIDAL_SURFACE";
    let spline = support.records.iter().any(|item| item.name == "B_SPLINE_SURFACE");
    let (major, minor) = if torus {
        (support.params()[2].as_f64().ok_or("Missing major radius")?, support.params()[3].as_f64().ok_or("Missing minor radius")?)
    } else {
        (0., 0.)
    };
    let pcurves = exchange.entities.values().filter(|entity| entity.name() == "PCURVE" &&
        entity.params()[1].as_ref_id() == Some(id)).count();
    emit(key, [f64::from(torus), f64::from(spline), major, minor, pcurves as f64]);
    if key == "exact-step" {
        let solid = *written.solids.first().ok_or("Expected a closed solid")?;
        let restored = read_solid(&exchange, solid, units::Context::default())?.brep;
        let mut kernel = Kernel::default();
        let mut body = to_kernel_body(&mut kernel, &restored, true)?;
        let area = brep_area(&kernel, &mut body, 1e-8).map_err(|e| format!("Round area: {e:?}"))?;
        let volume = brep_volume_default(&kernel, &mut body, 1e-8).map_err(|e| format!("Round volume: {e:?}"))?;
        emit("closed-round", [restored.faces.len() as f64, area, volume]);
    }
    Ok(())
}

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
