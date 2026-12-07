use super::{FIXTURE, emit};
use solidcore_record::step::{
    geom::{BSplineCurve, Curve, KnotSpec, Logical, Surface, Trim, TrimPreference},
    p21, read::Reader, units,
};
use std::{error::Error, sync::Arc};

fn logical(value: Logical) -> f64 {
    match value { Logical::Unknown => 0., Logical::False => 1., Logical::True => 2. }
}

fn specification(value: KnotSpec) -> f64 {
    match value {
        KnotSpec::Unspecified => 0., KnotSpec::UniformKnots => 1.,
        KnotSpec::QuasiUniformKnots => 2., KnotSpec::PiecewiseBezierKnots => 3.,
    }
}

fn spline_data(spline: &BSplineCurve) -> Vec<f64> {
    let mut values = vec![
        spline.degree as f64, spline.points.len() as f64, spline.knots.len() as f64,
        // Put Unspecified first, as in the managed enum.
        f64::from((spline.form as u8 + 1) % 6), logical(spline.closed),
        logical(spline.self_intersect), specification(spline.knot_spec),
    ];
    values.extend(spline.points.iter().flatten());
    values.extend(&spline.knots);
    values.extend(spline.multiplicities.iter().map(|&m| m as f64));
    values.extend(spline.weights.iter().flatten());
    values
}

fn trim_data(curve: &Curve) -> Result<Vec<f64>, Box<dyn Error>> {
    let Curve::Trimmed { trim_1, trim_2, sense, preference, .. } = curve else {
        return Err("expected curve trim".into());
    };
    let preference = match preference {
        TrimPreference::Unspecified => 0., TrimPreference::Cartesian => 1., TrimPreference::Parameter => 2.,
    };
    let mut values = vec![f64::from(*sense), preference, trim_1.len() as f64, trim_2.len() as f64];
    for item in trim_1.iter().chain(trim_2) {
        match item {
            Trim::Point(point) => {
                values.push(0.);
                values.extend(point);
            }
            Trim::Parameter(parameter) => values.extend([1., *parameter]),
        }
    }
    Ok(values)
}

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(FIXTURE)?;
    let mut reader = Reader::new(&exchange, units::context(&exchange, 103).units);
    for id in [20, 21, 22, 23, 24, 25, 76, 85, 87] {
        let curve = reader.curve(id)?;
        let Curve::BSpline(spline) = &*curve else { return Err("expected spline curve".into()) };
        emit(&format!("authored-spline-curve-{id}"), &spline_data(spline));
    }
    let polyline = reader.curve(26)?;
    let Curve::Polyline(points) = &*polyline else { return Err("expected polyline".into()) };
    emit("authored-polyline", &points.iter().flatten().copied().collect::<Vec<_>>());
    for id in [40, 41, 42, 43, 44, 45, 77] {
        let surface = reader.surface(id)?;
        let Surface::BSpline(spline) = &*surface else { return Err("expected spline surface".into()) };
        let mut values = vec![
            spline.u_degree as f64, spline.v_degree as f64, spline.points.len() as f64,
            spline.points[0].len() as f64, spline.u_knots.len() as f64, spline.v_knots.len() as f64,
            f64::from((spline.form as u8 + 1) % 11), logical(spline.u_closed), logical(spline.v_closed),
            logical(spline.self_intersect), specification(spline.knot_spec),
        ];
        values.extend(spline.points.iter().flatten().flatten());
        values.extend(&spline.u_knots);
        values.extend(spline.u_multiplicities.iter().map(|&m| m as f64));
        values.extend(&spline.v_knots);
        values.extend(spline.v_multiplicities.iter().map(|&m| m as f64));
        values.extend(spline.weights.iter().flatten().flatten());
        emit(&format!("authored-spline-surface-{id}"), &values);
    }
    for id in [30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 69, 75, 86] {
        emit(&format!("authored-trim-{id}"), &trim_data(reader.curve(id)?.as_ref())?);
    }
    for id in [50, 51, 52] {
        let surface = reader.surface(id)?;
        let Surface::RectangularTrimmed { u1, u2, v1, v2, u_sense, v_sense, .. } = &*surface
            else { return Err("expected rectangle".into()) };
        emit(&format!("authored-rectangle-{id}"), &[*u1, *v1, *u2, *v2, f64::from(*u_sense), f64::from(*v_sense)]);
    }
    let mixed = reader.pcurve(83)?;
    let plain = reader.pcurve(84)?;
    for (id, curve) in [(83, mixed.curve.as_ref()), (84, plain.curve.as_ref())] {
        let Curve::Trimmed { basis, .. } = curve else { return Err("expected pcurve trim".into()) };
        let Curve::BSpline(spline) = basis.as_ref() else { return Err("expected pcurve spline".into()) };
        emit(&format!("authored-chart-trim-{id}"), &trim_data(curve)?);
        emit(&format!("authored-chart-spline-{id}"), &spline_data(spline));
    }
    let curve = reader.curve(20)?;
    let surface = reader.surface(40)?;
    emit("authored-spline-sharing", &[f64::from(Arc::ptr_eq(&curve, &reader.curve(20)?)),
        f64::from(Arc::ptr_eq(&surface, &reader.surface(40)?))]);
    for id in [60, 61, 62, 63, 64, 65, 66, 67, 68, 70, 71, 72, 73] {
        let invalid = if matches!(id, 66 | 68 | 71) { reader.surface(id).is_err() } else { reader.curve(id).is_err() };
        emit(&format!("authored-reject-{id}"), &[f64::from(invalid)]);
    }
    Ok(())
}
