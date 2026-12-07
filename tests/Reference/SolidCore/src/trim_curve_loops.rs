use solidcore::{
    Kernel, Point3, Result, Vec2, Vec3,
    curve::curve::Curve,
    geom::{extent1d::Extent1d, extent2d::Extent2d},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_curve_n_lib::TrimMode,
        b_spline_surface::{BSplineSurface, p1::SurfParamType}, b_spline_surface_n_lib::p2::OrientType,
        crv_basic::Curve as Net, math::CPoint, srf_basic},
    primitive::api_trim_ops::trim_surface_with_3d_curves,
    surface::{plane::Plane, surface::Surface},
    topology::{brep::p1, trimming_tools::curve_loops::{CurveIntersections, CurveKey, CurveLoops, IsoXSectSegment, LoopObject}},
};

fn main() -> Result<()> {
    let k = Kernel::default();
    let keys: Vec<_> = (0..14).map(CurveKey).collect();
    let mut orientations = vec![OrientType::Same; 14];
    orientations[1] = OrientType::Opposite;
    let layout = CurveLoops::from_loops(&[4, 6, 4], Some(&keys), None, &orientations);
    for (name, first, second) in [
        ("ordinary-junction", 5, 6), ("reversed-junction", 6, 5),
        ("wrapped-junction", 4, 9), ("different-loops", 3, 4), ("nonadjacent", 4, 7),
    ] {
        match layout.find_entering_and_leaving(first, second) {
            Ok((enter, leave)) => println!("{name}\t{enter}\t{leave}"),
            Err(_) => println!("{name}\t-1\t-1"),
        }
    }
    let pair_keys = [CurveKey(0), CurveKey(1)];
    let pair = CurveLoops::from_loops(&[2], Some(&pair_keys), None, &orientations[..2]);
    let (enter, leave) = pair.find_entering_and_leaving(0, 1)?;
    println!("two-use-junction\t{enter}\t{leave}");
    let mut appended = CurveLoops::new();
    appended.append_loop(&layout, 1)?;
    appended.append_loop(&layout, 0)?;
    appended.insert_into_loops(CurveKey(15), CurveKey(1))?;
    emit_layout("append-insert", &appended);

    let xy = [
        ([0., 1.], [1., 0.]), ([2., 1.], [1., 0.]), ([2., 1.], [1., 2.]), ([1., 2.], [0., 1.]),
        ([0., 0.], [2., 0.]), ([2., 0.], [4., 0.]), ([4., 0.], [4., 3.]),
        ([4., 3.], [2., 3.]), ([2., 3.], [0., 3.]), ([0., 3.], [0., 0.]),
        ([5., 0.], [6., 0.]), ([6., 0.], [6., 1.]), ([6., 1.], [5., 1.]), ([5., 1.], [5., 0.]),
    ];
    let mut uv = build_curves(&xy, 2, 0.)?;
    let mut spatial = build_curves(&xy, 3, 5.)?;
    let domain = Extent2d::from_bounds(0., 0., 6., 3.);
    let plane = Surface::from(Plane::new(Point3::new(0., 0., 5.), Vec3::X, Vec3::Y, Vec2::new(1., 1.), &domain));
    for (name, index, param, axis, iso) in [
        ("uv-corner-touch", 2, 0., SurfParamType::U, 2.),
        ("uv-corner-cross", 2, 0., SurfParamType::V, 1.),
        ("uv-interior", 5, 0.5, SurfParamType::U, 3.),
        ("uv-loop-wrap", 4, 0., SurfParamType::V, 0.1),
        ("uv-near-start", 5, 0.0005, SurfParamType::U, 2.),
    ] {
        emit_sample(name, &k, &layout, &uv, index, param, axis, iso, &plane, &domain)?;
    }
    emit_sample("spatial-touch", &k, &layout, &spatial, 2, 0., SurfParamType::U, 2., &plane, &domain)?;
    spatial[1] = make_line(xy[1], 3, 6.)?;
    emit_sample("spatial-off-surface", &k, &layout, &spatial, 2, 0., SurfParamType::U, 2., &plane, &domain)?;

    let mut split = layout.clone();
    let mut cut = IsoXSectSegment::new(CurveKey(uv.len()));
    uv.push(make_line(([2., -1.], [2., 4.]), 2, 0.)?);
    cut.interval = Extent1d::from_min_max(0.2, 0.8);
    (cut.start_enter, cut.start_leave) = (4, 5);
    (cut.end_enter, cut.end_leave) = (7, 8);
    split.insert_iso_xsect_segment(&k, &mut uv, &mut cut)?;
    emit_layout("split-middle", &split);
    let segment = &uv[15];
    let range = segment.natural_interval();
    let p = segment.evaluate_point(&k, range.min())?;
    let q = segment.evaluate_point(&k, range.max())?;
    println!("cut-geometry\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        range.min(), range.max(), p.x, p.y, q.x, q.y);
    let linear = make_line(([0., 0.], [4., 0.]), 3, 0.)?;
    remap("contact-linear", &k, &layout, linear, &[0.499, 0.501, 0.506, 0.9, 1.2, 0.9], 0.01)?;
    let stationary = Net::new(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(1., 0., 0., 1.),
        CPoint::new(0., 0., 0., 1.)], 2, vec![0., 0., 0., 1., 1., 1.])?;
    remap("contact-zero-tangent", &k, &layout, Curve::from(BSplineCurve::from_nurb(stationary, 3, false)),
        &[0.499, 0.503, 0.507, 0.9, 1.2, 0.9], 1e-6)?;
    crease_control_hull(&mut Kernel::default())?;
    Ok(())
}

fn remap(name: &str, k: &Kernel, layout: &CurveLoops, original: Curve, parameters: &[f64], tolerance: f64) -> Result<()> {
    let mut retained = original.copy(k)?;
    let mut additional = original;
    retained.trim(k, &mut Extent1d::from_min_max(0., 0.5), TrimMode::Notify)?;
    additional.trim(k, &mut Extent1d::from_min_max(0.5, 1.), TrimMode::Notify)?;
    let mut section = CurveIntersections::new(None, SurfParamType::U, 0.);
    section.solutions.set_size(parameters.len());
    for (i, &parameter) in parameters.iter().enumerate() {
        let contact = section.solutions.get_mut(i).unwrap();
        contact.objects[1] = Some(LoopObject::Curve(CurveKey(if i == parameters.len() - 1 { 2 } else { 0 })));
        contact.start.parameters[1] = parameter;
    }
    let mut contacts = [section];
    layout.update_solution_objects(k, &[retained, additional], &mut contacts, CurveKey(0), CurveKey(1), tolerance)?;
    print!("{name}");
    for i in 0..parameters.len() {
        let contact = contacts[0].solutions.get(i).unwrap();
        let Some(LoopObject::Curve(CurveKey(index))) = contact.objects[1] else { unreachable!() };
        print!("\t{index}\t{:.17e}", contact.start.parameters[1]);
    }
    println!();
    Ok(())
}

fn crease_control_hull(k: &mut Kernel) -> Result<()> {
    let point = |u: f64, v: f64| Point3::new(u, v, 2. * (u - 0.5));
    let rows = [0.0_f64, 0.5, 1.].into_iter().map(|u| {
        vec![CPoint::new(u, 0., (2. * u - 1.).max(0.), 1.), CPoint::new(u, 1., (2. * u - 1.).max(0.), 1.)]
    }).collect();
    let net = srf_basic::Surface::new(rows, 1, 1, vec![0., 0., 0.5, 1., 1.], vec![0., 0., 1., 1.])?;
    let support = Surface::from(BSplineSurface::from_nurb(net, false));
    let corners = [point(0.8, 0.2), point(0.9, 0.2), point(0.9, 0.8), point(0.8, 0.8)];
    let mut boundaries = Vec::new();
    for endpoints in corners.windows(2) {
        boundaries.push(Curve::from(BSplineCurve::create_line_segment(3, endpoints[0], endpoints[1])?));
    }
    let bowed = [corners[3], point(0.3, 0.5), corners[0]].into_iter()
        .map(|p| CPoint::new(p.x, p.y, p.z, 1.)).collect();
    boundaries.push(Curve::from(BSplineCurve::from_nurb(Net::new(bowed, 2, vec![0., 0., 0., 1., 1., 1.])?, 3, false)));
    let mut body = trim_surface_with_3d_curves(k, support, &[4], boundaries)?;
    let area = solidcore::mass::integrator::properties::brep_area(k, &mut body, 1e-9)?;
    println!("crease-control-hull\t{}\t{}\t{}\t{area:.17e}",
        p1::faces(&body, None)?.len(), p1::edges(&body, None)?.len(), p1::vertices(&body, None)?.len());
    Ok(())
}

fn build_curves(lines: &[([f64; 2], [f64; 2])], dim: u64, z: f64) -> Result<Vec<Curve>> {
    lines.iter().map(|&line| make_line(line, dim, z)).collect()
}

fn make_line(([ax, ay], [bx, by]): ([f64; 2], [f64; 2]), dim: u64, z: f64) -> Result<Curve> {
    Ok(Curve::from(BSplineCurve::create_line_segment(dim, Point3::new(ax, ay, z), Point3::new(bx, by, z))?))
}

fn emit_layout(label: &str, value: &CurveLoops) {
    print!("{label}\t{}", value.loop_counts.len());
    for count in &value.loop_counts { print!("\t{count}"); }
    for (key, sense) in value.curves.iter().zip(&value.orients) {
        print!("\t{}\t{}", key.0, u8::from(*sense == OrientType::Opposite));
    }
    println!();
}

#[allow(clippy::too_many_arguments)]
fn emit_sample(label: &str, k: &Kernel, loops: &CurveLoops, store: &[Curve], index: usize, parameter: f64,
    axis: SurfParamType, iso: f64, surface: &Surface, domain: &Extent2d) -> Result<()> {
    let (a, b) = loops.sample_nearby_points(k, store, CurveKey(index), parameter)?;
    let section = CurveIntersections::new(None, axis, iso);
    let same = loops.is_same_side_intersection(k, store, CurveKey(index), parameter, &section, surface, domain, 1e-6)?;
    println!("{label}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}",
        a.x, a.y, a.z, b.x, b.y, b.z, u8::from(same));
    Ok(())
}
