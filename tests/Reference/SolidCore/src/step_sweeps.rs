use solidcore_step::{
    geom::{Associated, Curve, Logical, Surface},
    p21,
    read::{Reader, Units},
    units,
};
use solidcore_record::brep::{Curve as RecordCurve, Frame, Surface as RecordSurface};
use solidcore_step::write::topology;
use std::{error::Error, f64::consts::FRAC_PI_2};

pub fn run() -> Result<(), Box<dyn Error>> {
    authored_sweeps()?;
    let exchange = p21::parse(include_str!("../../Step/step_sweeps.stp"))?;
    let mut reader = Reader::new(&exchange, Units::default());
    for (id, samples) in [
        (10, [[0., 0.], [FRAC_PI_2, 0.], [0.4, 0.2], [2., -0.5]]),
        (13, [[0., 0.], [FRAC_PI_2, 0.5], [0.4, 0.25], [2., -0.5]]),
        (18, [[0., 0.], [FRAC_PI_2, 1.], [0.4, -0.5], [2., 3.5]]),
        (19, [[0., 0.], [0.5, -0.5], [0.4, 0.25], [2., 3.5]]),
        (21, [[0., 0.], [0.5, -0.5], [0.4, 0.25], [1., 3.5]]),
        (30, [[0., 1.], [FRAC_PI_2, 1.2], [0.4, 0.2], [2., -0.5]]),
        (31, [[0., 1.], [FRAC_PI_2, 1.2], [0.4, 0.2], [2., -0.5]]),
        (32, [[0., 1.], [FRAC_PI_2, 1.2], [0.4, 0.2], [2., -0.5]]),
        (36, [[0.2, 0.3], [0.5, 0.5], [0.4, 0.2], [0.8, 0.25]]),
        (37, [[0., 1.], [FRAC_PI_2, 1.2], [0.4, 0.2], [2., -0.5]]),
        (38, [[0., 1.], [0.5, -0.5], [0.4, 0.2], [2., -0.5]]),
        (39, [[0., 0.], [FRAC_PI_2, 0.], [0.4, 0.2], [2., -0.5]]),
    ] {
        let surface = reader.surface(id)?;
        let mut values = Vec::new();
        for [u, v] in samples {
            values.extend([u, v]);
            values.extend(surface.point(u, v).ok_or_else(|| format!("Surface #{id} at ({u},{v})"))?);
        }
        emit(&format!("surface-{id}"), &values);
        let written = super::step_exchange::written_surface(&surface)?;
        let mut values = Vec::new();
        for [u, v] in samples {
            values.extend([u, v]);
            values.extend(written.point(u, v).ok_or_else(|| format!("Written surface #{id} at ({u},{v})"))?);
        }
        emit(&format!("written-surface-{id}"), &values);
    }
    for id in [30, 31, 32, 33, 34, 35, 36, 37, 38, 39] {
        let offset = reader.surface(id)?;
        let written = super::step_exchange::written_surface(&offset)?;
        for (prefix, source) in [("", &offset), ("written-", &written)] {
            let Surface::Offset { distance, self_intersect, .. } = &**source else {
                return Err("Expected an offset surface.".into());
            };
            emit(&format!("{prefix}surface-data-{id}"), &[*distance, flag(*self_intersect)]);
        }
    }
    for id in [41, 43, 44, 45] {
        let offset = reader.curve(id)?;
        let written = super::step_exchange::written_curve(&offset)?;
        for (prefix, source) in [("", &offset), ("written-", &written)] {
            let Curve::OffsetCurve3d { distance, self_intersect, ref_direction, .. } = &**source else {
                return Err("Expected an offset curve.".into());
            };
            emit(&format!("{prefix}curve-data-{id}"), &[
                *distance, flag(*self_intersect), ref_direction[0], ref_direction[1], ref_direction[2],
                f64::from(source.point(0.5).is_some()),
            ]);
        }
    }
    let errors = [46, 47, 50, 51, 52, 53, 54].map(|id| f64::from(
        if matches!(id, 50 | 51 | 52 | 54) { reader.surface(id).is_err() } else { reader.curve(id).is_err() }
    ));
    emit("errors", &errors);

    let mut inch = Reader::new(&exchange, units::context(&exchange, 120).units);
    for id in 91..=94 {
        let curve = inch.curve(id)?;
        let Curve::SurfaceCurve { associated, .. } = &*curve else { return Err("Expected a surface curve.".into()) };
        let Some(Associated::Pcurve(pc)) = associated.first() else { return Err("Expected a pcurve.".into()) };
        let uv = pc.curve.point(0.5).ok_or("UV point")?;
        let point = pc.surface.point(uv[0], uv[1]).ok_or("Lift")?;
        emit(&format!("uv-{id}"), &[uv[0], uv[1], point[0], point[1], point[2]]);
    }
    let rect = inch.surface(90)?;
    let Surface::RectangularTrimmed { u1, u2, v1, v2, .. } = &*rect else { return Err("Expected a rectangle.".into()) };
    emit("rectangle", &[*u1, *v1, *u2, *v2]);
    placed_revolutions()?;
    Ok(())
}

fn authored_sweeps() -> Result<(), Box<dyn Error>> {
    use solidcore_record::step::{geom::{Curve, Logical, Surface}, p21, read::Reader, units};
    use std::sync::Arc;
    let exchange = p21::parse(include_str!("../../Step/step_sweeps.stp"))?;
    let mut reader = Reader::new(&exchange, units::context(&exchange, 120).units);
    let flag = |value| match value {
        Logical::True => 1., Logical::False => 0., Logical::Unknown => -1.,
    };
    for (id, profile_id) in [(10, 8), (18, 16), (97, 16), (99, 16)] {
        let surface = reader.surface(id)?;
        let Surface::Revolution { profile, axis } = surface.as_ref() else { return Err("expected authored revolution".into()) };
        assert!(Arc::ptr_eq(profile, &reader.curve(profile_id)?));
        let mut values = axis.origin.to_vec();
        values.push(f64::from(axis.direction.is_some()));
        values.extend(axis.direction.unwrap_or_default());
        emit(&format!("authored-revolution-{id}"), &values);
    }
    for (id, profile_id) in [(13, 11), (19, 16), (21, 70), (57, 11)] {
        let surface = reader.surface(id)?;
        let Surface::Extrusion { profile, vector } = surface.as_ref() else { return Err("expected authored extrusion".into()) };
        assert!(Arc::ptr_eq(profile, &reader.curve(profile_id)?));
        let mut values = vector.orientation.to_vec();
        values.push(vector.magnitude);
        values.extend(vector.scale);
        emit(&format!("authored-extrusion-{id}"), &values);
    }
    for (id, basis_id) in [(30, 25), (31, 25), (32, 31), (33, 20), (34, 25), (35, 34), (36, 75), (37, 26), (38, 19), (39, 10)] {
        let surface = reader.surface(id)?;
        let Surface::Offset { basis, distance, self_intersect } = surface.as_ref() else { return Err("expected authored surface offset".into()) };
        assert!(Arc::ptr_eq(basis, &reader.surface(basis_id)?));
        emit(&format!("authored-offset-surface-{id}"), &[*distance, flag(*self_intersect)]);
    }
    for (id, basis_id) in [(41, 40), (43, 42), (44, 42), (45, 42), (55, 40)] {
        let curve = reader.curve(id)?;
        let Curve::OffsetCurve3d { basis, distance, self_intersect, ref_direction } = curve.as_ref() else {
            return Err("expected authored curve offset".into());
        };
        assert!(Arc::ptr_eq(basis, &reader.curve(basis_id)?));
        let [x, y, z] = *ref_direction;
        emit(&format!("authored-offset-curve-{id}"), &[*distance, flag(*self_intersect), x, y, z]);
    }
    emit("authored-sweep-errors", &[
        f64::from(reader.curve(46).is_err()), f64::from(reader.curve(47).is_err()),
        f64::from(reader.surface(50).is_err()), f64::from(reader.surface(51).is_err()),
        f64::from(reader.surface(52).is_err()), f64::from(reader.curve(53).is_err()),
        f64::from(reader.surface(54).is_err()),
    ]);
    Ok(())
}

fn placed_revolutions() -> Result<(), Box<dyn Error>> {
    let circle = RecordCurve::Circle {
        frame: Frame { origin: [5., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 0., 1.] },
        radius: 2.,
    };
    let ellipse = RecordCurve::Ellipse {
        frame: Frame { origin: [5., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 0., 1.] },
        radii: [2., 1.5],
    };
    let points = [[3., 0., -1.], [4., 0., 0.5], [2., 0., 2.]];
    let knots = vec![-1., -1., -1., 2., 2., 2.];
    let spline = RecordCurve::Spline { points: points.into(), knots: knots.clone() };
    let rational = RecordCurve::RationalSpline {
        knots,
        homogeneous: vec![[3., 0., -1., 1.], [3., 0., 0.375, 0.75], [2., 0., 2., 1.]],
    };
    let segment = RecordCurve::Line { start: points[0], end: points[2] };
    let polyline = RecordCurve::Polyline { points: points.into() };
    let rotated = [[0., 2., 0., 0.], [0., 0., 2., 0.], [2., 0., 0., 0.], [2., 3., 4., 1.]];
    let mirrored = [[-2., 0., 0., 0.], [0., 2., 0., 0.], [0., 0., 3., 0.], [2., -1., 4., 1.]];
    let make = |profile, matrix, forward| RecordSurface::PlacedRevolution {
        profile: Box::new(profile), origin: [0.; 3], axis: [0., 0., 1.], matrix, forward,
    };
    let samples = [[0., 0.3], [FRAC_PI_2, 0.5], [0.4, 0.75], [2., 0.2]];
    for (key, source, forward) in [
        ("circle", make(circle.clone(), rotated, false), false),
        ("ellipse", make(ellipse, rotated, false), false),
        ("spline", make(spline.clone(), mirrored, false), false),
        ("rational", make(rational, mirrored, true), true),
        ("segment", make(segment, mirrored, true), true),
        ("polyline", make(polyline, mirrored, true), true),
    ] {
        let (geometry, map) = topology::surface(&source)?;
        let written = super::step_exchange::written_surface(&geometry)?;
        let mut values: Vec<_> = map.m.into_iter().flatten().collect();
        let mut samples = samples;
        if key == "polyline" {
            samples[3][1] = 1.2;
        }
        for [angle, t] in samples {
            let [u, v] = if forward { [t, angle] } else { [angle, t] };
            let [x, y] = map.apply([u, v]);
            values.extend([u, v]);
            values.extend(written.point(x, y).ok_or("Placed revolution point")?);
        }
        emit(&format!("placed-{key}"), &values);
    }

    let mut shear = mirrored;
    shear[2][0] = 1.;
    let mut singular = mirrored;
    singular[2][2] = 0.;
    let mut uneven = mirrored;
    uneven[1][1] = 4.;
    let invalid = [make(spline.clone(), shear, false), make(spline.clone(), singular, false),
        make(spline, uneven, false), make(circle, mirrored, false)];
    emit("placed-errors", &invalid.map(|source| f64::from(topology::surface(&source).is_err())));
    Ok(())
}

fn flag(logical: Logical) -> f64 {
    match logical {
        Logical::True => 1.,
        Logical::False => 0.,
        Logical::Unknown => -1.,
    }
}

fn emit(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
