use solidcore::{
    curve::from_parameters::from_parameters, kernel::Kernel,
    nurbs::b_spline_surface::p1::SurfParamType,
    primitive::primitive_creation::SweepOptions,
    sweep::api_brep::create_curve_sweep_with_placements, Point2,
};
use solidcore_record::brep::Curve;
use std::f64::consts::FRAC_1_SQRT_2 as W;

pub(super) fn run() {
    let mut kernel = Kernel::new(&Default::default());
    let profile = Curve::RationalSpline {
        knots: [vec![0.; 4], vec![1.; 4]].concat(),
        homogeneous: weighted(&[[0., -0.2, 0.1, 1.], [0., 0.14, 0.28, 0.8],
            [0., -0.08, 0.47, 1.2], [0., 0.22, 0.65, 1.]]),
    };
    let profile = from_parameters(&kernel, &solidcore_convert::curve(&profile).unwrap(), [0., 1.])
        .unwrap().curve;
    for (name, points, knots) in [
        ("arc", vec![[0., 0., 0., 1.], [1., 0., 0., W], [1., 1., 0., 1.]],
            vec![0., 0., 0., 1., 1., 1.]),
        ("line-arc", vec![[0., 0., 0., 1.], [1., 0., 0., 1.], [2., 0., 0., 1.],
            [3., 0., 0., W], [3., 1., 0., 1.]], vec![0., 0., 0., 0.4, 0.4, 1., 1., 1.]),
        ("spatial-arcs", vec![[0., 0., 0., 1.], [1., 0., 0., W], [1., 1., 0., 1.],
            [1., 2., 0., W], [1., 2., 1., 1.]], vec![0., 0., 0., 0.4, 0.4, 1., 1., 1.]),
    ] {
        let path = Curve::RationalSpline { homogeneous: weighted(&points), knots };
        let path = from_parameters(&kernel, &solidcore_convert::curve(&path).unwrap(), [0., 1.])
            .unwrap().curve;
        let options = SweepOptions { profile_at_path_start: true, ..SweepOptions::default() };
        let result = create_curve_sweep_with_placements(&mut kernel, &[Some(&profile)], Some(&path),
            None, None, Some(&options)).unwrap();
        let body = &result.sweep.brep;
        let mut row = Vec::new();
        for (u, v) in [(0.08, 0.15), (0.24, 0.6), (0.38, 0.85), (0.42, 0.2), (0.69, 0.56), (0.92, 0.79)] {
            let uv = Point2::new(u, v);
            let face = result.sweep.side_faces.iter().find_map(|&id| {
                let surface = body.face(id).unwrap().surface.as_ref()?;
                let sweep = surface.procedural_sweep()?;
                let domain = sweep.net().natural_uv_domain();
                (domain.u_interval().min() <= u && u <= domain.u_interval().max() &&
                    domain.v_interval().min() <= v && v <= domain.v_interval().max()).then_some(sweep)
            }).unwrap_or_else(|| panic!("missing procedural wall for {name} at {uv:?}"));
            let jet = face.definition().evaluate_definition(uv, 1, 1).unwrap();
            let net = face.net().evaluate_point(uv).unwrap();
            row.extend([u, v, face.bound()]);
            for point in [jet[0][0], jet[1][0], jet[0][1], net] {
                row.extend([point.x, point.y, point.z]);
            }
        }
        super::row(&format!("procedural-path-sweep-{name}"), row);
        if name == "line-arc" {
            let joint = Point2::new(0.4, 0.6);
            let mut both = Vec::new();
            for left in [true, false] {
                let jet = result.sweep.side_faces.iter().find_map(|&id| {
                    let surface = body.face(id).unwrap().surface.as_ref()?;
                    let sweep = surface.procedural_sweep()?;
                    let domain = sweep.net().natural_uv_domain().u_interval();
                    if left && !(domain.min() < joint.x && joint.x <= domain.max()) ||
                        !left && !(domain.min() <= joint.x && joint.x < domain.max()) {
                        return None;
                    }
                    if domain.min() < joint.x && joint.x < domain.max() {
                        let (first, second) = surface.split_at(&kernel, joint.x, SurfParamType::U).unwrap();
                        let piece = if left { first } else { second };
                        return Some(piece.procedural_sweep().unwrap().evaluate(&kernel, joint, 1, 1).unwrap());
                    }
                    Some(sweep.evaluate(&kernel, joint, 1, 1).unwrap())
                }).expect("missing procedural half at the joint");
                for vector in [jet[0][0], jet[1][0], jet[0][1]] {
                    both.extend([vector.x, vector.y, vector.z]);
                }
            }
            super::row("procedural-path-sweep-joint", both);
        }
    }
}

fn weighted(points: &[[f64; 4]]) -> Vec<[f64; 4]> {
    points.iter().map(|&[x, y, z, w]| [x * w, y * w, z * w, w]).collect()
}
