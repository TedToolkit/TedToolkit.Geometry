use solidcore_record::brep::{Curve as RecordCurve, Curve2, Frame, Surface as RecordSurface};
use solidcore_step::{
    geom::{Associated, Curve, Pcurve, PreferredRep, SurfaceCurveKind},
    p21,
    read::{Reader, Units},
    units,
    write::topology,
};
use std::{error::Error, f64::consts::FRAC_PI_2, sync::Arc};

pub fn run() -> Result<(), Box<dyn Error>> {
    authored_associations()?;
    let exchange = p21::parse(include_str!("../../Step/step_pcurves.stp"))?;
    let mut metric = Reader::new(&exchange, Units::default());
    let seam = metric.curve(31)?;
    let written = super::step_exchange::written_curve(&seam)?;
    for (prefix, source) in [("", &seam), ("written-", &written)] {
        let Curve::SurfaceCurve { kind, associated, master, curve_3d } = &**source else {
            return Err("Expected a seam curve.".into());
        };
        let [Associated::Pcurve(first), Associated::Pcurve(second)] = associated.as_slice() else {
            return Err("Expected two pcurves.".into());
        };
        emit(&format!("{prefix}seam"), &[kind_code(*kind), preference_code(*master), f64::from(Arc::ptr_eq(&first.surface, &second.surface))]);
        observe(&format!("{prefix}seam-1"), first, [0., 2.], true)?;
        observe(&format!("{prefix}seam-2"), second, [0., 2.], true)?;
        emit(&format!("{prefix}seam-spatial"), &curve_3d.point(3.).ok_or("seam spatial sample")?);
    }

    let mut inch = Reader::new(&exchange, units::context(&exchange, 120).units);
    let imperial = inch.curve(58)?;
    observe("imperial", first_pcurve(&imperial)?, [0., 2.], true)?;
    emit("imperial-spatial", &imperial.point(2.).ok_or("imperial spatial sample")?);
    let written = super::step_exchange::written_curve(&imperial)?;
    observe("written-imperial", first_pcurve(&written)?, [0., 2.], true)?;
    emit("written-imperial-spatial", &written.point(2.).ok_or("written imperial spatial sample")?);
    let mut associations = Vec::new();
    let mut written_associations = Vec::new();
    for id in [58, 59, 60] {
        let curve = inch.curve(id)?;
        let written = super::step_exchange::written_curve(&curve)?;
        for (output, source) in [(&mut associations, &curve), (&mut written_associations, &written)] {
            let Curve::SurfaceCurve { kind, associated, master, .. } = &**source else {
                return Err("Expected a surface curve.".into());
            };
            output.extend([kind_code(*kind), preference_code(*master), associated.len() as f64]);
            output.extend(associated.iter().map(|a| f64::from(matches!(a, Associated::Pcurve(_)))));
        }
    }
    emit("associations", &associations);
    emit("written-associations", &written_associations);

    for (id, samples, lift) in [
        (45, [0., 2.], true),
        (46, [0., 2.], true),
        (47, [0., 2.], true),
        (48, [0., 2.], false),
        (50, [0., 2.], true),
        (66, [0.25, 0.75], true),
        (69, [0.75, 0.25], true),
        (83, [0., FRAC_PI_2], true),
        (123, [0.5, 1.5], true),
        (126, [-0.5, 1.5], true),
    ] {
        let curve = inch.curve(id + 200)?;
        observe(&format!("pcurve-{id}"), first_pcurve(&curve)?, samples, lift)?;
        let written = super::step_exchange::written_curve(&curve)?;
        observe(&format!("written-pcurve-{id}"), first_pcurve(&written)?, samples, lift)?;
    }
    let invalid = [284, 287, 288, 289, 90, 91, 95, 297, 133].map(|id| f64::from(inch.curve(id).is_err()));
    emit("errors", &invalid);
    mapped_pcurves()?;
    Ok(())
}

fn authored_associations() -> Result<(), Box<dyn Error>> {
    use solidcore_record::step::{geom::{Associated, Curve}, p21, read::Reader, units};
    let exchange = p21::parse(include_str!("../../Step/step_pcurves.stp"))?;
    let mut reader = Reader::new(&exchange, units::context(&exchange, 120).units);
    for id in [31, 58, 59, 60] {
        let curve = reader.curve(id)?;
        let Curve::SurfaceCurve { kind, master, associated, .. } = curve.as_ref() else {
            return Err("expected authored surface curve".into());
        };
        let mut values = vec![f64::from(*kind as u8), f64::from(*master as u8)];
        values.extend(associated.iter().map(|item| f64::from(matches!(item, Associated::Pcurve(_)))));
        emit(&format!("authored-associations-{id}"), &values);
    }
    for id in [26, 30, 45, 46, 47, 48, 50] {
        let parameter = reader.pcurve(id)?;
        let Curve::Line { origin, vector } = parameter.curve.as_ref() else {
            return Err("expected authored line in a chart".into());
        };
        let mut values = origin.to_vec();
        values.extend(vector.orientation);
        values.push(vector.magnitude);
        values.extend(vector.scale);
        emit(&format!("authored-chart-line-{id}"), &values);
    }
    let first = reader.pcurve(26)?;
    let cylinder = reader.pcurve(45)?;
    let plane = reader.pcurve(46)?;
    let trimmed = reader.pcurve(50)?;
    emit("authored-association-sharing", &[
        f64::from(Arc::ptr_eq(&first.surface, &reader.pcurve(30)?.surface)),
        f64::from(Arc::ptr_eq(&cylinder.curve, &trimmed.curve)),
        f64::from(Arc::ptr_eq(&cylinder.curve, &plane.curve)),
    ]);
    emit("authored-association-errors", &[
        f64::from(reader.pcurve(87).is_err()), f64::from(reader.pcurve(88).is_err()),
        f64::from(reader.pcurve(89).is_err()), f64::from(reader.curve(90).is_err()),
        f64::from(reader.curve(91).is_err()), f64::from(reader.pcurve(84).is_err()),
        f64::from(reader.pcurve(97).is_err()), f64::from(reader.pcurve(132).is_err()),
    ]);
    Ok(())
}

fn mapped_pcurves() -> Result<(), Box<dyn Error>> {
    let plane = RecordSurface::Plane { origin: [1., 2., 3.], u_axis: [2., 0., 0.], v_axis: [1., 3., 0.] };
    let revolution = RecordSurface::PlacedRevolution {
        profile: Box::new(RecordCurve::Circle {
            frame: Frame { origin: [5., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 0., 1.] },
            radius: 2.,
        }),
        origin: [0.; 3], axis: [0., 0., 1.],
        matrix: [[-2., 0., 0., 0.], [0., 2., 0., 0.], [0., 0., 2., 0.], [2., -1., 4., 1.]],
        forward: true,
    };
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let polynomial = Curve2::Spline { knots: knots.clone(), points: vec![[0.2, 0.25], [0.4, 0.75], [0.8, 1.25]] };
    let rational = Curve2::RationalSpline {
        knots: knots.clone(), homogeneous: vec![[0.2, -0.25, 1.], [0.8, -1.5, 2.], [0.8, -1.25, 1.]],
    };
    for (key, support, trim) in [("mapped-plane", plane, polynomial), ("mapped-revolution", revolution, rational)] {
        let (surface, map) = topology::surface(&support)?;
        let pcurve = topology::pcurve(&trim, map)?;
        let associated = Curve::SurfaceCurve {
            kind: SurfaceCurveKind::Surface,
            curve_3d: Arc::new(Curve::Polyline(vec![[0.; 3], [1., 0., 0.]])),
            associated: vec![Associated::Pcurve(Pcurve { surface: Arc::new(surface), curve: Arc::new(pcurve) })],
            master: PreferredRep::Curve3d,
        };
        let exchanged = super::step_exchange::written_curve(&associated)?;
        observe(key, first_pcurve(&exchanged)?, [0.25, 0.75], true)?;
    }
    let bad = Curve2::RationalSpline { knots, homogeneous: vec![[1., 1., 1.], [1., 1., 0.], [1., 1., 1.]] };
    emit("mapped-errors", &[f64::from(topology::pcurve(&bad, topology::Map::IDENTITY).is_err())]);
    Ok(())
}

fn first_pcurve(curve: &Curve) -> Result<&Pcurve, Box<dyn Error>> {
    if let Curve::SurfaceCurve { associated, .. } = curve
        && let Some(Associated::Pcurve(pcurve)) = associated.first()
    {
        return Ok(pcurve);
    }
    Err("Expected an associated pcurve.".into())
}

fn observe(key: &str, pcurve: &Pcurve, parameters: [f64; 2], lift: bool) -> Result<(), Box<dyn Error>> {
    let mut values = Vec::new();
    for t in parameters {
        let uv = pcurve.curve.point(t).ok_or("UV sample")?;
        values.extend([t, uv[0], uv[1]]);
        if lift {
            values.extend(pcurve.surface.point(uv[0], uv[1]).ok_or("lifted sample")?);
        }
    }
    emit(key, &values);
    Ok(())
}

fn kind_code(kind: SurfaceCurveKind) -> f64 {
    match kind {
        SurfaceCurveKind::Surface => 0.,
        SurfaceCurveKind::Seam => 1.,
        SurfaceCurveKind::Intersection => 2.,
        SurfaceCurveKind::BoundedSurface => 3.,
    }
}

fn preference_code(preferred: PreferredRep) -> f64 {
    match preferred {
        PreferredRep::Curve3d => 0.,
        PreferredRep::PcurveS1 => 1.,
        PreferredRep::PcurveS2 => 2.,
    }
}

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
