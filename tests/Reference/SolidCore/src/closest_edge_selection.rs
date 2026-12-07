use solidcore::{
    Brep, Kernel, Result,
    curve::{curve::Curve, line::Line},
    geom::{extent1d::Extent1d, tools::find_edge},
    math::Vec3,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::CPoint},
    topology::{EdgeId, brep::p1::edges},
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let mut brep = Brep::new();
    emit("empty", &kernel, &brep, Vec3::ZERO)?;
    let line = |y| Curve::from(Line::infinite(Vec3::new(0., y, 0.), Vec3::X, 3, false));
    add(&kernel, &mut brep, line(0.), (2., 5.))?;
    emit("line-trim", &kernel, &brep, Vec3::ZERO)?;
    add(&kernel, &mut brep, line(2.), (-3., 1.))?;
    emit("competing-edge", &kernel, &brep, Vec3::new(0., 0.5, 0.))?;
    add(&kernel, &mut brep, line(-2.), (-3., 1.))?;
    emit("tied-edges", &kernel, &brep, Vec3::new(-1., 0., 0.))?;

    let net = crv_basic::Curve::new(vec![
        CPoint::new(0., 1., 0., 1.),
        CPoint::new(8., 2., 1., 2.),
        CPoint::new(4., 4., 4., 4.),
    ], 2, vec![0., 0., 0., 1., 1., 1.])?;
    let spline = Curve::from(BSplineCurve::from_nurb(net, 3, true));
    let mut rational = Brep::new();
    add(&kernel, &mut rational, spline, (0.15, 0.8))?;
    emit("rational-interior", &kernel, &rational, Vec3::new(20. / 9., 0., 2. / 3.))?;
    emit("rational-trim", &kernel, &rational, Vec3::ZERO)?;
    Ok(())
}

fn add(kernel: &Kernel, brep: &mut Brep, curve: Curve, range: (f64, f64)) -> Result<EdgeId> {
    let start = brep.add_vertex(curve.evaluate_point(kernel, range.0)?)?;
    let end = brep.add_vertex(curve.evaluate_point(kernel, range.1)?)?;
    let id = brep.add_edge(start, end)?;
    let edge = brep.edge_mut(id)?;
    edge.curve = Some(curve);
    edge.interval = Extent1d::from_min_max(range.0, range.1);
    Ok(id)
}

fn emit(name: &str, kernel: &Kernel, brep: &Brep, query: Vec3) -> Result<()> {
    if let Some(hit) = find_edge(kernel, brep, query)? {
        let id = edges(brep, None)?[hit.index];
        let point = brep.edge(id)?.curve.as_ref().unwrap().evaluate_point(kernel, hit.parameter)?;
        println!("{name}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            hit.index, hit.parameter, point.x, point.y, point.z, point.distance(query));
    } else {
        println!("{name}\t0");
    }
    Ok(())
}
