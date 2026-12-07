use solidcore::{
    Brep, Kernel, Point3, Result, Vec3,
    geom::axis2_placement::Axis2Placement,
    mass::integrator::properties::brep_volume_default,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::CPoint},
    primitive::api_primitives::{create_box, create_cylinder},
    surface::surface::Surface,
    topology::{
        api_projection::{SurfaceProjection, project_curve_onto_surface},
        brep::{mirror::mirror, p1, validation::{CheckLevel, check_brep}},
        edge, vertex,
    },
};

fn main() -> Result<()> {
    let mut k = Kernel::default();
    let plane = Axis2Placement::new(Point3::new(2., -1., 0.5), Vec3::new(1., 1., 0.), Vec3::new(-1., 1., 2.));
    let mut cube = create_box(&mut k, Point3::new(-1., 2., 3.), 2., 3., 4.)?;
    let mut cylinder = create_cylinder(&mut k, Point3::new(1., 2., -1.), 1.5, 2.)?;
    for (key, body) in [("box", &mut cube), ("cylinder", &mut cylinder)] {
        mirror(&mut k, body, &plane)?;
        emit_body(&mut k, key, body)?;
    }

    let surface = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::ZERO, Point3::X, Point3::Y, Point3::new(1., 1., 0.),
    )?);
    let ruled = Surface::from(BSplineSurface::create_bilinear_surface(
        Point3::ZERO, Point3::X, Point3::Y, Point3::new(1., 1., 0.2),
    )?);
    for (key, controls) in [
        ("projection-line", vec![[0.15, 0.25, 2., 1.], [0.85, 0.75, 3., 1.]]),
        ("projection-clipped", vec![[-0.2, 0.3, 0.5, 1.], [1.2, 0.7, 0.5, 1.]]),
        ("projection-miss", vec![[-0.8, 0.2, 0.1, 1.], [-0.3, 0.8, 0.1, 1.]]),
        ("projection-rational", vec![[0.15, 0.2, 0.1, 1.], [0.3, 0.8, 0.1, 0.5], [0.85, 0.75, 0.1, 1.]]),
        ("projection-ruled", vec![[0.1, 0.4, 0.008, 1.], [0.9, 0.4, 0.072, 1.]]),
    ] {
        let count = controls.len();
        let rational = controls.iter().any(|p| p[3] != 1.);
        let points = controls.into_iter().map(|[x, y, z, w]| CPoint::new(x * w, y * w, z * w, w)).collect();
        let curve = BSplineCurve::from_nurb(crv_basic::Curve::new(points, count - 1,
            [vec![2.; count], vec![6.; count]].concat())?, 3, rational);
        let (mut uv, mut spatial) = (Vec::new(), Vec::new());
        let target = if key == "projection-ruled" { &ruled } else { &surface };
        project_curve_onto_surface(&k, Some(&curve), Some(target), SurfaceProjection {
            curves_2d: Some(&mut uv), curves_3d: Some(&mut spatial),
        })?;
        assert_eq!(uv.len(), spatial.len());
        print!("{key}\t{}", uv.len());
        for (parameters, lifted) in uv.iter().zip(&spatial) {
            for curve in [parameters, lifted] {
                let range = curve.natural_interval();
                emit([range.min(), range.max()]);
                for f in [0., 0.25, 0.5, 0.75, 1.] {
                    emit_point(curve.evaluate_point(&k, range.evaluate(f))?);
                }
            }
        }
        println!();
    }
    Ok(())
}

fn emit_body(k: &mut Kernel, key: &str, body: &mut Brep) -> Result<()> {
    let vertices = p1::vertices(body, None)?;
    let edges = p1::edges(body, None)?;
    let faces = p1::faces(body, None)?.len();
    let shells = p1::shells(k, body, None)?.len();
    let regions = p1::regions(body, None)?.len();
    let valid = check_brep(k, body, CheckLevel::Level2)?.is_valid();
    let volume = brep_volume_default(k, body, 1e-9)?;
    println!("{key}-counts\t{}\t{}\t{faces}\t{shells}\t{regions}\t{}\t{volume:.17e}",
        vertices.len(), edges.len(), u8::from(valid));
    print!("{key}-vertices");
    for id in vertices {
        emit_point(vertex::point(body, id)?);
    }
    println!();
    print!("{key}-edges");
    for id in edges {
        let range = edge::interval(body, id)?;
        let curve = edge::curve(body, id)?.expect("mirrored edge curve");
        for f in [0., 0.25, 0.5, 0.75, 1.] {
            emit_point(curve.evaluate_point(k, range.evaluate(f))?);
        }
    }
    println!();
    Ok(())
}

fn emit_point(p: Point3) { emit([p.x, p.y, p.z]); }

fn emit<const N: usize>(values: [f64; N]) {
    for value in values {
        print!("\t{value:.17e}");
    }
}
