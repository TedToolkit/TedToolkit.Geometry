use solidcore::{
    Kernel, Result, Vec3,
    curve::{
        curve::Curve,
        curve_cache::{CurveCache, CurveCacheOptions},
        ellipse::{Ellipse, EllipseOptions},
        hyperbola::Hyperbola,
        parabola::Parabola,
    },
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::{p1::BSplineCurve, p2::AnalyticCurve}, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};

fn main() -> Result<()> {
    let k = Kernel::default();
    let line_range = interval(2., 6.);
    let line = spline(1, vec![p(1., 2., 1.), p(5., 4., 1.)], vec![2., 2., 6., 6.])?;
    let weighted = spline(1, vec![CPoint::new(1., 2., 1., 1.), CPoint::new(10., 8., 2., 2.)],
        vec![2., 2., 6., 6.])?;
    let constant = spline(1, vec![p(1., 2., 1.), p(1., 2., 1.)], vec![2., 2., 6., 6.])?;
    let cubic = spline(3, vec![p(0., 0., 0.), p(1., 2., 0.), p(3., -1., 1.), p(4., 1., 0.)],
        vec![0., 0., 0., 0., 1., 1., 1., 1.])?;
    emit_form(&k, "line", &line, line_range)?;
    emit_form(&k, "line-clipped", &line, interval(3., 5.))?;
    emit_form(&k, "line-weighted", &weighted, line_range)?;
    emit_form(&k, "line-constant", &constant, line_range)?;
    emit_form(&k, "cubic-spline", &cubic, interval(0., 1.))?;

    let center = Vec3::new(1., -2., 3.);
    let opts = EllipseOptions::default();
    let quarter = Ellipse::new_circle(&k, center, Vec3::X, Vec3::Y, interval(0., 90.), 3., &opts)?;
    let major = Ellipse::new_circle(&k, center, Vec3::X, -Vec3::Y, interval(0., 270.), 3., &opts)?;
    let circle = Ellipse::new_circle(&k, center, Vec3::X, Vec3::Y, interval(0., 360.), 3., &opts)?;
    let ellipse = Ellipse::new(&k, center, Vec3::X, Vec3::Y, interval(0., 90.), 4., 2., &opts)?;
    for (name, form) in [
        ("rational-arc", &quarter), ("major-arc", &major), ("full-circle", &circle), ("ellipse-spline", &ellipse),
    ] {
        emit_form(&k, name, form.base(), form.base().natural_interval())?;
    }
    let full = quarter.base().natural_interval();
    emit_form(&k, "clipped-arc", quarter.base(), interval(full.evaluate(0.2), full.evaluate(0.75)))?;
    emit_arc(&k, "known-arc", &Curve::from(quarter))?;
    emit_arc(&k, "not-an-arc", &Curve::from(line))?;

    let mut hyperbola = Hyperbola::new(center, Vec3::X, Vec3::Y, interval(-0.6, 0.9), 1.3, 0.65, 3);
    hyperbola.make_nurb(None)?;
    let mut parabola = Parabola::new(center, Vec3::X, Vec3::Y, interval(-0.6, 0.9), 0.625, 3);
    parabola.make_nurb(None)?;
    emit_tree(&k, "exact-circle", Curve::from(circle))?;
    emit_tree(&k, "exact-ellipse", Curve::from(ellipse))?;
    emit_tree(&k, "exact-hyperbola", Curve::from(hyperbola))?;
    emit_tree(&k, "exact-parabola", Curve::from(parabola))?;
    Ok(())
}

fn interval(start: f64, end: f64) -> Extent1d { Extent1d::from_min_max(start, end) }

fn p(x: f64, y: f64, z: f64) -> CPoint { CPoint::new(x, y, z, NOW) }

fn spline(degree: usize, controls: Vec<CPoint>, knots: Vec<f64>) -> Result<BSplineCurve> {
    Ok(BSplineCurve::from_nurb(Nurb::new(controls, degree, knots)?, 3, false))
}

fn emit_arc(k: &Kernel, name: &str, curve: &Curve) -> Result<()> {
    print!("{name}");
    if let Some((frame, radius, start, end)) = curve.is_arc(k, 5, 1e-9)? {
        print!("\t1\t{radius:.17e}\t{:.17e}", (end - start).to_radians());
        point(frame.origin());
        point(frame.z_axis());
    } else {
        print!("\t0");
    }
    println!();
    Ok(())
}

fn emit_form(k: &Kernel, name: &str, curve: &BSplineCurve, range: Extent1d) -> Result<()> {
    print!("{name}");
    match curve.create_analytic_curve(k, &range)? {
        Some(AnalyticCurve::Line(line)) => {
            print!("\t1");
            point(line.evaluate_point(range.min()));
            point(line.evaluate_point(range.max()));
        }
        Some(AnalyticCurve::Circle(circle)) => {
            let (frame, radius, start, end) = circle.is_arc(k, 20, 1e-9)?.unwrap();
            print!("\t2\t{radius:.17e}\t{:.17e}", (end - start).to_radians());
            point(frame.origin());
            point(frame.z_axis());
            point(circle.base().evaluate_point(range.min())?);
            point(circle.base().evaluate_point(range.max())?);
        }
        None => print!("\t0"),
    }
    println!();
    Ok(())
}

fn emit_tree(k: &Kernel, name: &str, source: Curve) -> Result<()> {
    let domain = source.natural_interval();
    let options = CurveCacheOptions {
        chord_height_tolerance: 0.005,
        angle_tol_deg: 10.,
        make_full_tree: true,
        compute_aux_tree_data: true,
        ..CurveCacheOptions::default()
    };
    let mut cache = CurveCache::<u32>::new(source, domain, options);
    cache.tessellate(k)?;
    let tree = cache.tree().unwrap();
    let root = tree.node(tree.top_node().unwrap())?;
    print!("{name}\t{}\t{:.17e}\t{:.17e}", cache.span_count(), domain.min(), domain.max());
    point(root.bbox.min());
    point(root.bbox.max());
    for i in 0..=8 {
        point(cache.curve().evaluate_point(k, domain.evaluate(f64::from(i) / 8.))?);
    }
    println!();
    Ok(())
}

fn point(p: Vec3) { print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z); }
