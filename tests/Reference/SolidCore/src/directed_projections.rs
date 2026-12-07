use solidcore::{Kernel, Vec3, curve::curve::Curve,
    primitive::{api_curves::create_line_segment, api_primitives::{create_cylinder, create_plane}},
    sweep::directed::project_along, topology::brep::p1::ParallelProjectionOptions};

pub(super) fn run() {
    let mut k = Kernel::default();
    for (key, direction, distance) in [
        ("through", Vec3::new(0., 0., 4.), None), ("reversed", -Vec3::Z, None),
        ("limited", Vec3::Z, Some(4.)), ("short", Vec3::Z, Some(2.)),
        ("oblique", Vec3::new(0., 1., 2.), None), ("hole", Vec3::Z, None), ("cylinder", Vec3::Y, None),
    ] {
        let (mut body, allowed) = match key {
            "hole" => { let (body, face) = super::face_tool_sections::holed_spline(&mut k); (body, vec![face]) }
            "cylinder" => { let body = create_cylinder(&mut k, Vec3::ZERO, 2., 4.).unwrap();
                let allowed = body.face_list().to_vec(); (body, allowed) }
            _ => { let body = create_plane(&mut k, Vec3::ZERO, 6., 4.).unwrap(); let allowed = body.face_list().to_vec(); (body, allowed) }
        };
        let (a, b) = if key == "cylinder" { (Vec3::new(-1., -4., 2.), Vec3::new(1., -4., 2.)) }
            else { (Vec3::new(-2., 2., -3.), Vec3::new(8., 2., -3.)) };
        let line = Curve::from(create_line_segment(a, b).unwrap());
        let options = ParallelProjectionOptions { projection_distance: distance, approx_tol_3d: Some(1e-6), subset_faces: Some(&allowed),
            want_3d: true, want_uv: true, want_faces: true, ..ParallelProjectionOptions::default() };
        let result = project_along(&k, &mut body, &line, direction, &options).unwrap_or_else(|e| panic!("{key}: {e:?}"));
        let curves = result.curves_3d.unwrap();
        let mut data = vec![curves.len() as f64];
        for curve in curves {
            let range = curve.natural_interval();
            for fraction in [0., 1.] {
                let p = curve.evaluate_point(&k, range.evaluate(fraction)).unwrap();
                data.extend([p.x, p.y, p.z]);
            }
        }
        super::row(&format!("directed-projection-{key}"), data);
    }
}
