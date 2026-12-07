use solidcore::{
    Brep, Kernel, Point3, Result,
    curve::{curve::Curve, ellipse::Ellipse, line::Line},
    geom::{axis2_placement::Axis2Placement, extent1d::Extent1d},
    mass::integrator::properties::edge_length,
    nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::CPoint},
    primitive::api_primitives::create_box,
    topology::{EdgeId, brep::{p1, p3::new_brep, p5::create_wire_edge_from_curve, p6::copy_edges,
        validation::{CheckLevel, check_brep}}, edge},
};

fn main() -> Result<()> {
    let mut kernel = Kernel::default();
    let mut source = new_brep(&mut kernel, 1e-5, 1e-5)?;
    let line = Curve::from(Line::create_line_segment(3, Point3::new(0., 1., 0.), Point3::new(4., 3., 1.), None)?);
    let line = create_wire_edge_from_curve(&mut kernel, &mut source, line, Extent1d::from_min_max(0.25, 0.75))?;
    let circle = Curve::from(Ellipse::create_canonical_circle(&kernel, &Axis2Placement::IDENTITY, 2., None, None)?);
    let interval = circle.natural_interval();
    let circle = create_wire_edge_from_curve(&mut kernel, &mut source, circle, interval)?;
    let rational = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(vec![
        CPoint::new(0., 0., 1., 1.), CPoint::new(2., 1., 1., 0.5), CPoint::new(6., 3., 4., 2.),
    ], 2, vec![2., 2., 2., 6., 6., 6.])?, 3, true));
    let rational = create_wire_edge_from_curve(&mut kernel, &mut source, rational, Extent1d::from_min_max(2.5, 5.5))?;

    let mut empty = new_brep(&mut kernel, 1e-5, 1e-5)?;
    let copies = copy_edges(&mut kernel, &source, &[rational, line, circle, line], &mut empty)?;
    capture(&mut kernel, &mut empty, "wires", &copies)?;
    let mut target = create_box(&mut kernel, Point3::new(10., 0., 0.), 2., 2., 3.)?;
    let copies = copy_edges(&mut kernel, &source, &[line, rational], &mut target)?;
    capture(&mut kernel, &mut target, "append", &copies)?;
    let copies = copy_edges(&mut kernel, &source, &[], &mut target)?;
    capture(&mut kernel, &mut target, "empty-selection", &copies)?;
    Ok(())
}

fn capture(k: &mut Kernel, b: &mut Brep, key: &str, selected: &[EdgeId]) -> Result<()> {
    let valid = check_brep(k, b, CheckLevel::Level2)?.is_valid();
    print!("{key}\t{}\t{}\t{}\t{}\t{}", p1::faces(b, None)?.len(), p1::edges(b, None)?.len(), p1::vertices(b, None)?.len(),
        u8::from(valid), selected.len());
    for &id in selected {
        let interval = edge::interval(b, id)?;
        let curve = edge::curve(b, id)?.expect("copied curve");
        let length = edge_length(k, b, id, 1e-9)?;
        print!("\t{}\t{:.17e}\t{:.17e}\t{length:.17e}", u8::from(edge::is_closed(b, id)?), interval.min(), interval.max());
        for t in [0., 0.25, 0.5, 0.75, 1.] {
            let point = curve.evaluate_point(k, interval.evaluate(t))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
    }
    println!();
    Ok(())
}
