use solidcore::{
    Kernel, Result, Vec3,
    curve::{curve::Curve, curve_cache::{build_bezier_spans, create_bezier_segment_block, split_segment},
        hermite_curve::HermiteCurve},
    nurbs::{b_spline_curve::p1::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};

fn main() -> Result<()> {
    let k = Kernel::default();
    let rational = Nurb::new(vec![
        weighted([0., 0., 0.], 1.), weighted([1., 2., 0.], 0.5), weighted([3., 4., 0.], 2.), weighted([5., 0., 1.], 0.75),
    ], 2, vec![0., 0., 0., 0.4, 1., 1., 1.])?;
    emit("rational", &exact(&k, &rational)?);
    let jump = Nurb::new(vec![
        point([0., 0., 0.]), point([1., 0., 0.]), point([5., 0., 0.]), point([7., 1., 0.]),
    ], 1, vec![0., 0., 0.5, 0.5, 1., 1.])?;
    emit("jump", &exact(&k, &jump)?);

    let quartic = Nurb::new(vec![
        point([0., 0., 0.]), point([0., 2., 1.]), point([2., 7., -1.]), point([4., -3., 2.]), point([8., 1., 0.]),
    ], 4, vec![2., 2., 2., 2., 2., 5., 5., 5., 5., 5.])?;
    let curve = Curve::from(BSplineCurve::from_nurb(quartic, 3, false));
    let fit = build_bezier_spans(&k, &curve, &[2., 3.2, 5.])?;
    emit("quartic-fit", &fit);
    let (left, right) = split_segment(&k, &fit[0], &curve)?;
    emit("quartic-split", &[left, right]);
    let hermite = Curve::from(HermiteCurve::new(
        Vec3::ZERO, Vec3::new(3., 3., 0.), Vec3::new(4., 0., 0.), Vec3::new(3., -3., 0.), 3,
    ));
    emit("hermite", &create_bezier_segment_block(&k, None, &hermite)?);
    Ok(())
}

fn exact(k: &Kernel, source: &Nurb) -> Result<Vec<Nurb>> {
    create_bezier_segment_block(k, Some(source), &Curve::from(BSplineCurve::from_nurb(source.clone(), 3, false)))
}

fn point(p: [f64; 3]) -> CPoint { CPoint::new(p[0], p[1], p[2], NOW) }

fn weighted(p: [f64; 3], w: f64) -> CPoint { CPoint::new(p[0] * w, p[1] * w, p[2] * w, w) }

fn emit(name: &str, spans: &[Nurb]) {
    print!("{name}\t{}", spans.len());
    for span in spans {
        print!("\t{}\t{:.17e}\t{:.17e}", span.degree(), span.knots()[0], span.knots()[span.m()]);
        for c in span.cpts() {
            let w = if c.w == NOW { 1. } else { c.w };
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{w:.17e}", c.x / w, c.y / w, c.z / w);
        }
    }
    println!();
}
