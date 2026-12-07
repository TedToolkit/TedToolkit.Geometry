use solidcore::{
    curve::{curve::Curve, from_parameters::from_parameters, iso_curve::IsoCurve},
    geom::axis2_placement::Axis2Placement,
    kernel::Kernel,
    nurbs::b_spline_surface::p1::SurfParamType,
    surface::{procedural_blend::NetScope, surface::Surface as KernelSurface},
    sweep::screw::{screw_sweep, screw_sweep_radial},
    Point2, Point3, Vec3,
};
use solidcore_record::brep::Curve as RecordCurve;
use std::f64::consts::TAU;

pub(super) fn run() {
    let mut kernel = Kernel::new(&Default::default());
    let origin = Point3::new(1., -2., 3.);
    let axis = Vec3::new(0., 0., 2.);
    let corners = [[3., -2., 3.], [4., -2., 3.], [4., -2., 3.5], [3., -2., 3.5]];
    let profile: Vec<Curve> = (0..4).map(|i| {
        let record = RecordCurve::Spline {
            knots: vec![0., 0., 1., 1.], points: vec![corners[i], corners[(i + 1) % 4]],
        };
        from_parameters(&kernel, &solidcore_convert::curve(&record).unwrap(), [0., 1.]).unwrap().curve
    }).collect();
    for (name, pitch, radial, turns, tolerance) in [
        ("constant", 2.8, false, 0.7, 0.0005),
        ("radial", -2.8, true, 0.7, 0.0005),
        ("single", 2.8, false, 0.08, 0.01),
    ] {
        let body = if radial {
            screw_sweep_radial(&mut kernel, &profile, origin, axis, pitch, turns, &[(0.08, 0.1), (0.33, -0.22), (0.63, 0.35)], tolerance)
        } else {
            screw_sweep(&mut kernel, &profile, origin, axis, pitch, turns, tolerance)
        }.unwrap();
        let mut row = Vec::new();
        let mut net_row = Vec::new();
        let samples = if name == "single" {
            [(0.003, 0.26), (0.021, 0.7), (0.048, 0.52), (0.071, 0.73)]
        } else {
            [(0.03, 0.26), (0.15, 0.7), (0.48, 0.52), (0.68, 0.73)]
        };
        for (turn, w) in samples {
            let t = turn * TAU;
            let sample = body.face_list().iter().find_map(|&id| {
                let surface = body.face(id).unwrap().surface.as_ref()?;
                let face = surface.procedural_sweep()?;
                let definition = face.definition();
                let stations = definition.stations();
                if !(stations[0] <= t && t <= stations[stations.len() - 1]) {
                    return None;
                }
                let ([aw, at], [bw, bt], swapped) = definition.definition_map();
                let p = (w - aw) / bw;
                let q = (t - at) / bt;
                let uv = if swapped { Point2::new(q, p) } else { Point2::new(p, q) };
                let domain = face.net().natural_uv_domain();
                if !(domain.u_interval().min() <= uv.x && uv.x <= domain.u_interval().max()
                    && domain.v_interval().min() <= uv.y && uv.y <= domain.v_interval().max()) {
                    return None;
                }
                let (angle, rate) = definition.turn_at(t);
                let jet = definition.evaluate_definition(uv, 1, 1).unwrap();
                let point = jet[0][0];
                let (s_t, s_w) = if swapped { (jet[1][0], jet[0][1]) } else { (jet[0][1], jet[1][0]) };
                let dv = s_w * (1. / bw);
                // Pick the first radial side by its height and its outward profile tangent.
                if (point.z - (origin.z + pitch * angle / TAU)).abs() >= 1e-10 ||
                    (dv.x * angle.cos() + dv.y * angle.sin()) <= 0.99 {
                    return None;
                }
                let net = face.net().evaluate_point(uv).unwrap();
                if name == "single" && turn == 0.021 {
                    emit_retained(&kernel, surface, uv, t, w, swapped);
                }
                Some((
                    [angle, w, point.x, point.y, point.z,
                        s_t.x / (bt * rate), s_t.y / (bt * rate), s_t.z / (bt * rate), dv.x, dv.y, dv.z],
                    [t, angle, w, rate, face.bound(), net.x, net.y, net.z, (stations.len() - 1) as f64],
                ))
            }).unwrap_or_else(|| panic!("missing screw definition for {name} at {turn}"));
            row.extend(sample.0);
            net_row.extend(sample.1);
        }
        if name != "single" {
            super::row(&format!("screw-sweep-definition-{name}"), row);
        }
        super::row(&format!("screw-sweep-form-{name}"), net_row);
    }
    emit_solids(corners, origin, axis);
}

fn emit_retained(k: &Kernel, surface: &KernelSurface, uv: Point2, t: f64, w: f64, swapped: bool) {
    let original = surface.procedural_sweep().unwrap();
    let bound = original.bound();
    let exact = original.evaluate_point(k, uv).unwrap();
    let below = NetScope::with_tolerance(k, bound * 0.5, || original.evaluate_point(k, uv).unwrap());
    let at = NetScope::with_tolerance(k, bound, || original.evaluate_point(k, uv).unwrap());
    assert_eq!(exact, below);
    assert_eq!(at, original.net().evaluate_point(uv).unwrap());

    let copied = surface.copy(k).unwrap();
    let rotation_axis = if swapped { SurfParamType::U } else { SurfParamType::V };
    let (piece, _) = copied.split_at(k, 0.04 * TAU, rotation_axis).unwrap();
    let mut reversed = copied.copy(k).unwrap();
    reversed.reverse(k, rotation_axis).unwrap();
    let domain = reversed.procedural_sweep().unwrap().net().natural_uv_domain();
    let reversed_uv = if swapped {
        Point2::new(domain.u_interval().min() + domain.u_interval().max() - uv.x, uv.y)
    } else {
        Point2::new(uv.x, domain.v_interval().min() + domain.v_interval().max() - uv.y)
    };
    let mut exchanged = copied.copy(k).unwrap();
    exchanged.swap_uv(k).unwrap();
    let mut moved = copied.copy(k).unwrap();
    let placement = Axis2Placement::new(Point3::new(4., -2., 5.), Vec3::Y, -Vec3::X);
    moved.transform(k, &placement, Some(Vec3::new(2., 2., 2.))).unwrap();
    let mut stretched = copied.copy(k).unwrap();
    stretched.transform(k, &placement, Some(Vec3::new(2., 1., 2.))).unwrap();
    assert!(stretched.procedural_sweep().is_none());
    let mut row = vec![t, w, bound, moved.procedural_sweep().unwrap().bound()];
    for point in [exact, at, copied.procedural_sweep().unwrap().evaluate_point(k, uv).unwrap(),
        piece.procedural_sweep().unwrap().evaluate_point(k, uv).unwrap(),
        reversed.procedural_sweep().unwrap().evaluate_point(k, reversed_uv).unwrap(),
        exchanged.procedural_sweep().unwrap().evaluate_point(k, Point2::new(uv.y, uv.x)).unwrap(),
        moved.procedural_sweep().unwrap().evaluate_point(k, uv).unwrap(),
    ] {
        row.extend([point.x, point.y, point.z]);
    }
    super::row("screw-sweep-retained", row);

    let fixed_axis = if swapped { SurfParamType::V } else { SurfParamType::U };
    let fixed = if swapped { uv.y } else { uv.x };
    let along = if swapped { uv.x } else { uv.y };
    let iso = IsoCurve::from_surface(k, copied, fixed_axis, fixed, false, false).unwrap();
    let mut iso_row = vec![t, w];
    for point in iso.evaluate(k, along, 3, false, false).unwrap() {
        iso_row.extend([point.x, point.y, point.z]);
    }
    super::row("screw-sweep-implicit-iso", iso_row);
}

fn emit_solids(corners: [[f64; 3]; 4], origin: Point3, axis: Vec3) {
    use solidcore_ops::sweep::{screw_sweep, Curve};
    use solidcore_record::brep::Surface;

    let profile: Vec<_> = (0..4).map(|i| Curve::Line { start: corners[i], end: corners[(i + 1) % 4] }).collect();
    let law = [(0.08, 0.1), (0.33, -0.22), (0.63, 0.35)];
    for (name, pitch, turns, radial) in [
        ("constant", 2.8, 0.7, None),
        ("radial", -2.8, 0.7, Some(law.as_slice())),
        ("multi-turn", 2.8, 1.3, None),
    ] {
        let body = screw_sweep(&profile, [origin.x, origin.y, origin.z], [axis.x, axis.y, axis.z],
            pitch, turns, radial, 0.0005).unwrap();
        let (record, _) = body.to_record().unwrap();
        let cylinders = record.faces.iter().filter(|face| matches!(face.surface,
            Surface::Cylinder { .. } | Surface::Cone { half_angle: 0., .. })).count();
        let caps = record.faces.iter().filter(|face| matches!(face.surface, Surface::Plane { .. })).count();
        let (lo, hi) = body.bounds().unwrap();
        super::row(&format!("screw-sweep-body-{name}"), [
            record.faces.len() as f64, record.edges.len() as f64, record.vertices.len() as f64,
            record.regions.len() as f64, cylinders as f64, caps as f64, body.area(1e-7).unwrap(),
            body.volume(1e-7).unwrap(), lo[0], lo[1], lo[2], hi[0], hi[1], hi[2],
        ]);
    }
}
