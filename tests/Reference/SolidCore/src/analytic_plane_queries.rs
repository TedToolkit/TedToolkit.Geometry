use solidcore::{
    Kernel, Result,
    geom::{
        extent1d::Extent1d, extent2d::Extent2d, global_solver::SolverOperation,
        solution_array::SolutionType, vector2d::Vec2,
    },
    math::Vec3,
    nurbs::b_spline_surface::SurfParamType,
    surface::{
        plane::Plane,
        surface::{p2::TsectCurveType, p4::NoObject},
    },
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let bounds = Extent2d::from_bounds(-1., 0.25, 2., 1.5);
    let plane = chart(Vec3::new(3., -2., 5.), Vec3::Y, -Vec3::X, Vec2::new(2., 3.), bounds)?;
    let on = |u, v| plane.evaluate_point_fast(Vec2::new(u, v));
    let uv = Vec2::new(0.65, 0.75);
    let source = on(uv.x, uv.y);
    let projected = plane.project_point_to_uv_domain(source + 4. * Vec3::Z);
    let derivatives = plane.evaluate(uv, 1, 1, true)?;
    print!("chart");
    emit([projected.x, projected.y]);
    for p in [source, derivatives[1][0], derivatives[0][1], plane.evaluate_normal(),
        plane.base().evaluate_point(uv)?] {
        emit([p.x, p.y, p.z]);
    }
    println!();

    for (name, mode, u, v, h, tolerance, target) in [
        ("closest-outside", SolverOperation::Minimize, 2.5, 0.1, 1., 1e-8, None),
        ("normal", SolverOperation::Normalize, 0.4, 0.9, 0.7, 1e-8, None),
        ("normal-miss", SolverOperation::Normalize, 2.03, 0.9, 0.7, 0.02, None),
        ("on-surface", SolverOperation::Intersect, 2.01, 0.9, 0.01, 0.03, None),
        ("distance-limit", SolverOperation::Minimize, 0.4, 0.9, 0.7, 1e-8, Some(0.6)),
    ] {
        let values = plane.drop_point_fast::<NoObject>(&bounds, mode, on(u, v) + h * Vec3::Z, tolerance, target, None)?;
        print!("drop-{name}\t{}", values.len());
        if let Some(hit) = values.as_slice().first() {
            let u = hit.start.parameters[0];
            let v = hit.start.parameters[1];
            let point = on(u, v);
            emit([u, v, point.x, point.y, point.z, hit.start.solution_value]);
        }
        println!();
    }

    for (name, origin, direction, range, tolerance) in [
        ("transverse", source + 4. * Vec3::Z, -2. * Vec3::Z, None, 1e-8),
        ("outside", on(2.05, 0.75) + 4. * Vec3::Z, -2. * Vec3::Z, None, 1e-8),
        ("near-edge", on(2.01, 0.75) + 4. * Vec3::Z, -2. * Vec3::Z, None, 0.03),
        ("short", source + 4. * Vec3::Z, -2. * Vec3::Z, Some(Extent1d::from_min_max(0., 1.9)), 1e-8),
        ("overlap", on(-2., 0.75), Vec3::Y, None, 1e-8),
        ("overlap-reverse", on(2.5, 0.75), -Vec3::Y, None, 1e-8),
        ("overlap-clipped", on(-2., 0.75), Vec3::Y, Some(Extent1d::from_min_max(3., 7.)), 1e-8),
        ("parallel-near", on(-2., 0.75) + 0.004 * Vec3::Z, Vec3::Y, None, 0.01),
        ("parallel-separate", on(-2., 0.75) + 0.004 * Vec3::Z, Vec3::Y, None, 1e-8),
    ] {
        let result = plane.global_line_intersect(&kernel, NoObject, &bounds, origin, direction,
            range.as_ref(), false, tolerance)?;
        print!("line-{name}\t{}", result.len());
        if let Some(hit) = result.as_slice().first() {
            let overlap = hit.solution_type == SolutionType::RangeOfValues;
            print!("\t{}", u8::from(overlap));
            for end in [&hit.start, if overlap { &hit.end } else { &hit.start }] {
                let [t, u, v] = <[f64; 3]>::try_from(&end.parameters[..3]).unwrap();
                let point = on(u, v);
                emit([t, u, v, point.x, point.y, point.z, end.solution_value]);
            }
        }
        println!();
    }

    for (name, kind, fix) in [("const-u", SurfParamType::U, uv.x), ("const-v", SurfParamType::V, uv.y)] {
        let iso = plane.create_iso_parametric_curve(kind, fix, Some(&bounds), false)?;
        let interval = iso.curve.natural_interval();
        print!("iso-{name}");
        emit([interval.min(), interval.max(), iso.max_gap_3d]);
        for t in [interval.min(), interval.mid(), interval.max()] {
            let p = iso.curve.evaluate_point(t);
            emit([p.x, p.y, p.z]);
        }
        println!();
    }

    let displaced = plane.create_offset_surface(&kernel, -0.75)?;
    let p = displaced.evaluate_point_fast(uv);
    let normal = displaced.evaluate_normal();
    print!("offset");
    emit([p.x, p.y, p.z, normal.x, normal.y, normal.z]);
    println!();
    sections(&kernel)?;
    Ok(())
}

fn sections(kernel: &Kernel) -> Result<()> {
    let chart1 = Extent2d::from_bounds(-2., -1., 2., 2.);
    let a = chart(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), chart1)?;
    for (name, min_varying) in [("crossing", 0.5), ("touching", 2.), ("clipped-miss", 3.)] {
        let chart2 = Extent2d::from_bounds(min_varying, -1., 4., 2.);
        let b = chart(Vec3::X, Vec3::Y, Vec3::Z, Vec2::new(1., 1.), chart2)?;
        emit_pair(name, kernel, &a, &chart1, &b, &chart2, true)?;
    }
    for (name, origin) in [
        ("coincident", Vec3::new(0.4, 0.3, 0.)),
        ("parallel", Vec3::new(0., 0., 0.5)),
        ("coincident-disjoint", Vec3::new(10., 0., 0.)),
    ] {
        let chart2 = Extent2d::from_bounds(-0.5, -0.5, 1., 1.);
        let b = chart(origin, Vec3::Y, Vec3::X, Vec2::new(1., 1.), chart2)?;
        emit_pair(name, kernel, &a, &chart1, &b, &chart2, true)?;
    }
    let about = Extent2d::from_bounds(-1., -1., 1., 1.);
    let a = Plane::from_normal(Vec3::ZERO, Vec3::Z);
    let b = Plane::from_normal(Vec3::X, Vec3::X);
    emit_pair("unbounded", kernel, &a, &about, &b, &about, false)
}

fn emit_pair(name: &str, kernel: &Kernel, a: &Plane, da: &Extent2d, b: &Plane, db: &Extent2d, bounded: bool) -> Result<()> {
    let (more, result, warning) = a.intersect_with_plane(kernel, da, b, db, Some(1e-8))?;
    assert!(warning.is_none());
    let kind = if more { 3 }
        else if result.curves_3d.is_empty() { 0 }
        else if result.curve_types[0] == TsectCurveType::Touching { 2 }
        else { 1 };
    print!("pair-{name}\t{kind}");
    if let Some(curve) = result.curves_3d.first() {
        let ivl = curve.natural_interval();
        let (lo, hi) = if bounded { (ivl.min(), ivl.max()) } else { (0., 1.) };
        for t in [lo, hi] {
            let p = curve.evaluate_point(kernel, t)?;
            emit([p.x, p.y, p.z]);
        }
    }
    println!();
    Ok(())
}

fn chart(origin: Vec3, x: Vec3, y: Vec3, scale: Vec2, bounds: Extent2d) -> Result<Plane> {
    let mut result = Plane::new(origin, x, y, scale, &bounds);
    result.make_nurb()?;
    Ok(result)
}

fn emit<const N: usize>(values: [f64; N]) {
    for item in values {
        print!("\t{item:.17e}");
    }
}
