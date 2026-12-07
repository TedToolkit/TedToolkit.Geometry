use solidcore::{
    Kernel, Result, SolidError, Vec3,
    curve::{curve::Curve, curve_cache::{BezierAux1d, CurveCache, CurveCacheOptions}, hermite_curve::HermiteCurve},
    geom::extent1d::Extent1d,
    nurbs::{b_spline_curve::p1::BSplineCurve, crv_basic::Curve as Nurb, math::{CPoint, NOW}},
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let domain = Extent1d::from_min_max(0., 1.);
    let options = CurveCacheOptions {
        chord_height_tolerance: 0.01,
        angle_tol_deg: 10.,
        ..CurveCacheOptions::default()
    };
    for (name, full, auxiliary) in [
        ("cubic-spans", false, false), ("cubic-full", true, true), ("cubic-compressed", false, true),
    ] {
        emit(&kernel, name, cubic()?, domain, CurveCacheOptions {
            make_full_tree: full, compute_aux_tree_data: auxiliary, ..options
        })?;
    }

    let line = curve(1, vec![point(0., 0., 0.), point(1., 0., 0.), point(2., 0., 0.), point(3., 0., 0.)],
        vec![0., 0., 0.25, 0.75, 1., 1.])?;
    let rational = curve(2, vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0.5, 1., 0., 0.5),
        CPoint::new(6., 8., 0., 2.), CPoint::new(3.75, 0., 0.75, 0.75)], vec![0., 0., 0., 0.4, 1., 1., 1.])?;
    let hermite = Curve::from(HermiteCurve::new(
        Vec3::ZERO, Vec3::new(3., 3., 0.), Vec3::new(4., 0., 0.), Vec3::new(3., -3., 0.), 3,
    ));
    let auxiliary = CurveCacheOptions { compute_aux_tree_data: true, ..options };
    emit(&kernel, "line-compressed", line, domain, auxiliary)?;
    emit(&kernel, "rational-window", rational, Extent1d::from_min_max(0.1, 0.8), auxiliary)?;
    emit(&kernel, "hermite", hermite, domain, auxiliary)?;

    let mut cache = CurveCache::<u32>::new(cubic()?, domain, CurveCacheOptions::default());
    let refused = matches!(cache.tessellate(&kernel), Err(SolidError::InvalidInput { .. }));
    println!("missing-tolerance\t{}", u32::from(refused));
    let limits = CurveCacheOptions { max_3d_distance: 1e-9, min_parametric_ratio: 0., ..options };
    let mut cache = CurveCache::<u32>::new(cubic()?, domain, limits);
    let refused = matches!(cache.tessellate(&kernel), Err(SolidError::InvalidInput {
        reason: "tessellation needs more than MAX_TESS_SPLITS splits", ..
    }));
    println!("split-limit\t{}", u32::from(refused));
    Ok(())
}

fn cubic() -> Result<Curve> {
    curve(3, vec![point(0., 0., 0.), point(1., 2., 0.), point(3., -1., 1.), point(4., 1., 0.), point(6., 0., 2.)],
        vec![0., 0., 0., 0., 0.5, 1., 1., 1., 1.])
}

fn curve(degree: usize, points: Vec<CPoint>, knots: Vec<f64>) -> Result<Curve> {
    Ok(Curve::from(BSplineCurve::from_nurb(Nurb::new(points, degree, knots)?, 3, false)))
}

fn point(x: f64, y: f64, z: f64) -> CPoint { CPoint::new(x, y, z, NOW) }

fn emit(kernel: &Kernel, name: &str, curve: Curve, domain: Extent1d, options: CurveCacheOptions) -> Result<()> {
    let mut cache = CurveCache::<u32>::new(curve, domain, options);
    cache.tessellate(kernel)?;
    let tree = cache.tree().unwrap();
    let top = tree.top_node().unwrap();
    print!("{name}\t{}", cache.span_count());
    for span in cache.spans() {
        write_aux(&span.aux);
    }

    let root = tree.node(top)?;
    write_point(root.bbox.min());
    write_point(root.bbox.max());
    let mut leaves = Vec::new();
    let mut pending = vec![top];
    while let Some(id) = pending.pop() {
        let node = tree.node(id)?;
        if let (Some(left), Some(right)) = (node.child1, node.child2) {
            pending.extend([right, left]);
        } else {
            leaves.push(tree.curve_aux(node)?);
        }
    }
    print!("\t{}", leaves.len());
    for leaf in leaves {
        write_aux(leaf);
    }
    if let Ok(root_aux) = tree.curve_aux(root) {
        print!("\t1");
        write_aux(root_aux);
    } else {
        print!("\t0");
    }
    println!();
    Ok(())
}

fn write_aux(aux: &BezierAux1d) {
    print!("\t{}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        aux.left, aux.right, aux.interval.min(), aux.interval.max(), aux.max_length,
        aux.max_chord_height_squared.sqrt(), aux.max_turning_angle_deg.to_radians());
    for p in aux.ends { write_point(p); }
}

fn write_point(p: Vec3) { print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z); }
