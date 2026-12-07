use super::{ANALYTIC, emit};
use solidcore_record::step::{
    geom::{Curve, P3, Placement, Surface},
    p21,
    read::Reader,
    units,
};
use std::{error::Error, sync::Arc};

fn optional(value: Option<P3>) -> [f64; 4] {
    let [x, y, z] = value.unwrap_or_default();
    [f64::from(value.is_some()), x, y, z]
}

fn placement(value: &Placement) -> Vec<f64> {
    let mut output = value.origin.to_vec();
    output.extend(optional(value.axis));
    output.extend(optional(value.ref_direction));
    output
}

fn emit_curve(name: &str, curve: &Curve) {
    let values = match curve {
        Curve::Line { origin, vector } => {
            let mut values = origin.to_vec();
            values.extend(vector.orientation);
            values.push(vector.magnitude);
            values.extend(vector.scale);
            values
        }
        Curve::Circle { position, radius } => conic(position, &[*radius]),
        Curve::Ellipse { position, semi_axis_1, semi_axis_2 } => conic(position, &[*semi_axis_1, *semi_axis_2]),
        Curve::Hyperbola { position, semi_axis, semi_imag_axis } => conic(position, &[*semi_axis, *semi_imag_axis]),
        Curve::Parabola { position, focal_dist } => conic(position, &[*focal_dist]),
        _ => panic!("expected an analytic curve"),
    };
    emit(name, &values);
}

fn conic(position: &Placement, lengths: &[f64]) -> Vec<f64> {
    let mut values = placement(position);
    values.extend(lengths);
    values
}

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let exchange = p21::parse(ANALYTIC)?;
    let mut reader = Reader::new(&exchange, units::context(&exchange, 9).units);
    for id in [23, 24, 25, 47, 54] {
        emit(&format!("authored-frame-{id}"), &placement(&reader.frame(id)?));
    }
    for id in [46, 70] {
        let axis = reader.axis1(id)?;
        let mut values = axis.origin.to_vec();
        values.extend(optional(axis.direction));
        emit(&format!("authored-axis-{id}"), &values);
    }
    emit("authored-direction", &reader.direction(69)?);
    for id in [30, 31, 32, 33, 34, 55] {
        emit_curve(&format!("authored-curve-{id}"), reader.curve(id)?.as_ref());
    }
    for id in [35, 36, 38, 39, 40, 56, 57, 58] {
        let surface = reader.surface(id)?;
        let values = match &*surface {
            Surface::Plane { position } => placement(position),
            Surface::Cylinder { position, radius } | Surface::Sphere { position, radius } => conic(position, &[*radius]),
            Surface::Cone { position, radius, semi_angle } => conic(position, &[*radius, *semi_angle]),
            Surface::Torus { position, major_radius, minor_radius } => conic(position, &[*major_radius, *minor_radius, -1.]),
            Surface::DegenerateTorus { position, major_radius, minor_radius, select_outer } =>
                conic(position, &[*major_radius, *minor_radius, f64::from(*select_outer)]),
            _ => panic!("expected an analytic surface"),
        };
        emit(&format!("authored-surface-{id}"), &values);
    }
    let mixed = reader.pcurve(63)?;
    let angular = reader.pcurve(64)?;
    emit_curve("authored-pcurve-63", &mixed.curve);
    emit_curve("authored-pcurve-64", &angular.curve);
    emit_curve("authored-pcurve-67", &reader.pcurve(67)?.curve);
    emit("authored-sharing", &[
        f64::from(Arc::ptr_eq(&mixed.curve, &reader.pcurve(63)?.curve)),
        f64::from(Arc::ptr_eq(&mixed.curve, &angular.curve)),
        f64::from(Arc::ptr_eq(&mixed.surface, &reader.surface(36)?)),
    ]);
    emit("authored-errors", &[
        f64::from(reader.direction(42).is_err()),
        f64::from(reader.curve(44).is_err()),
        f64::from(reader.curve(45).is_err()),
        f64::from(reader.pcurve(68).is_err()),
    ]);
    Ok(())
}
