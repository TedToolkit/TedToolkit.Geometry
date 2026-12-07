use solidcore::{
    Kernel, Point2, Point3, Result, Vec3,
    curve::{curve::Curve, ellipse::Ellipse, line::Line},
    geom::axis2_placement::Axis2Placement,
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic, math::CPoint, srf_basic},
    primitive::api_primitives::{create_cone_surface, create_cylinder_surface, create_plane_surface},
    surface::{sphere::Sphere, surface::Surface},
    topology::proto_topology::p1::api_transform::{TransformObject, api_rotate, api_scale, api_scale_by_pt, api_transform,
        api_translate, transform_independent_object},
};

fn main() -> Result<()> {
    let mut k = Kernel::default();
    let origin = Point3::new(1., -2., 3.);
    let pivot = Point3::new(5., -1., 2.);
    let turn = Axis2Placement::new(Point3::new(3., -2., 1.), Vec3::Y, -Vec3::X);
    let signed = Vec3::new(-2., 3., 0.5);
    let uniform = Vec3::new(2., 2., 2.);

    let points = [[1., 2., 3., 1.], [2., 3., -1., 0.5], [4., 1., 2., 1.5]];
    let mut rational = Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(
        points.into_iter().map(h).collect(), 2, vec![2., 2., 2., 6., 6., 6.],
    )?, 3, true));
    api_scale_by_pt(&mut k, Some(TransformObject::Curve(&mut rational)), pivot, signed)?;
    api_transform(&mut k, Some(TransformObject::Curve(&mut rational)), &turn)?;
    emit_curve(&k, "rational-curve", &rational, [2., 3., 5., 6.])?;

    let mut line = Curve::from(Line::create_line_segment(3, origin, Point3::new(2., 1., 4.), None)?);
    transform_independent_object(&mut k, Some(TransformObject::Curve(&mut line)), &turn, Some(signed))?;
    emit_curve(&k, "signed-line", &line, [0., 0.25, 0.75, 1.])?;

    let mut ellipse = Curve::from(Ellipse::create_canonical(&k, &Axis2Placement::new(origin, Vec3::X, Vec3::Y),
        3., 1.5, None, None)?);
    let refused = api_scale(&mut k, Some(TransformObject::Curve(&mut ellipse)), Vec3::new(2., 1., 2.)).is_err();
    let reflected = api_scale(&mut k, Some(TransformObject::Curve(&mut ellipse)), -uniform).is_err();
    let degenerate = api_rotate(&mut k, Some(TransformObject::Curve(&mut ellipse)), pivot, Vec3::ZERO, 55.).is_err();
    println!("curve-refusals\t{}\t{}\t{}", u8::from(refused), u8::from(reflected), u8::from(degenerate));
    api_scale(&mut k, Some(TransformObject::Curve(&mut ellipse)), uniform)?;
    api_rotate(&mut k, Some(TransformObject::Curve(&mut ellipse)), pivot, Vec3::new(0., 0., 2.), 90.)?;
    api_translate(&mut k, Some(TransformObject::Curve(&mut ellipse)), Vec3::new(-1., 2., 0.5))?;
    print!("ellipse");
    for degrees in [0., 25., 100., 300.] {
        emit(ellipse.evaluate_step_point(&k, degrees)?);
    }
    println!();

    let grid = vec![vec![h([0., 0., 0., 1.]), h([0., 3., 2., 2.])], vec![h([4., 0., 1., 0.5]), h([4., 3., 5., 1.5])]];
    let mut rational = Surface::from(BSplineSurface::from_nurb(srf_basic::Surface::new(
        grid, 1, 1, vec![1., 1., 3., 3.], vec![2., 2., 5., 5.],
    )?, true));
    api_scale_by_pt(&mut k, Some(TransformObject::Surface(&mut rational)), pivot, signed)?;
    api_transform(&mut k, Some(TransformObject::Surface(&mut rational)), &turn)?;
    emit_surface(&k, "rational-surface", &rational, [(1.25, 2.5), (2.1, 3.75), (2.9, 4.9)])?;

    let mut plane = Surface::from(create_plane_surface(origin, 4., 6.)?);
    let anisotropic = api_scale(&mut k, Some(TransformObject::Surface(&mut plane)), Vec3::new(2., 1., 2.)).is_err();
    let zero = api_scale(&mut k, Some(TransformObject::Surface(&mut plane)), Vec3::new(1., 0., 1.)).is_err();
    println!("surface-refusals\t{}\t{}", u8::from(anisotropic), u8::from(zero));
    transform_independent_object(&mut k, Some(TransformObject::Surface(&mut plane)), &turn, Some(uniform))?;
    emit_surface(&k, "plane", &plane, [(0.25, 0.5), (1.1, 1.75), (2.9, 4.9)])?;

    let sphere = Sphere::create_canonical(&k, &Axis2Placement::new(origin, Vec3::X, Vec3::Y), 1.5)?;
    let radial = [
        ("sphere", Surface::from(sphere), [(25., 5.), (100., 25.), (300., 55.)]),
        ("cylinder", Surface::from(create_cylinder_surface(&k, origin, 1.5, 4.)?), [(25., 1.), (100., 2.5), (300., 6.)]),
        ("cone", Surface::from(create_cone_surface(&k, origin, 1.5, 3.5, 4.)?), [(25., 1.), (100., 2.5), (300., 6.)]),
    ];
    for (key, mut value, stations) in radial {
        transform_independent_object(&mut k, Some(TransformObject::Surface(&mut value)), &turn, Some(uniform))?;
        print!("{key}");
        for (u, v) in stations {
            let d = value.evaluate_step(&k, Point2::new(u, v), 1, 1, Default::default())?;
            emit(d[0][0]);
            emit(d[1][0] * 1_f64.to_degrees());
            emit(if key == "sphere" { d[0][1] * 1_f64.to_degrees() } else { d[0][1] });
        }
        println!();
    }
    Ok(())
}

fn h([x, y, z, w]: [f64; 4]) -> CPoint { CPoint::new(x * w, y * w, z * w, w) }

fn emit_curve(k: &Kernel, key: &str, curve: &Curve, params: [f64; 4]) -> Result<()> {
    print!("{key}");
    for t in params {
        let d = curve.evaluate(k, t, 1, false, true)?;
        emit(d[0]);
        emit(d[1]);
    }
    println!();
    Ok(())
}

fn emit_surface(k: &Kernel, key: &str, surface: &Surface, params: [(f64, f64); 3]) -> Result<()> {
    print!("{key}");
    for (u, v) in params {
        let (point, du, dv) = surface.evaluate_1st_derivatives(k, Point2::new(u, v), false, false)?;
        emit(point);
        emit(du);
        emit(dv);
    }
    println!();
    Ok(())
}

fn emit(value: Vec3) { print!("\t{:.17e}\t{:.17e}\t{:.17e}", value.x, value.y, value.z); }
