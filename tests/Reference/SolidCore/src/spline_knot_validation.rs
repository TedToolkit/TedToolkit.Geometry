use solidcore::{
    Kernel,
    curve::from_parameters::uv_trim,
    error::EntityRef,
    geom::{assert_array::{AssertArray, ObjectKey}, extent1d::Extent1d, extent2d::Extent2d, vector2d::Vec2},
    math::{Point3, Vec3},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic,
        math::{CPoint, NOW, NOZ}},
    surface::{plane::Plane, surface::Surface},
    topology::brep::validation::{CheckLevel, check_brep},
};
use solidcore_record::brep::{Curve, Curve2, Loop};

#[path = "joined_sheet_fixture.rs"]
mod joined_sheet_fixture;

pub(super) fn run() {
    let k = Kernel::default();
    for case in 0..8 {
        let (degree, points, middle): (usize, &[[f64; 3]], &[f64]) = match case {
            0 => (1, &[[0., 0., 0.], [1., 0., 0.], [3., 0., 0.]], &[0.5]),
            1 | 6 => (1, &[[0., 0., 0.], [1., 0., 0.], [1., 1., 0.]], &[0.5]),
            2 => (2, &[[0., 0., 0.], [1., 0., 0.], [1., 0., 0.], [1.5, 0., 0.], [2., 0., 0.]], &[0.5, 0.5]),
            3 => (2, &[[0., 0., 0.], [0.5, 0., 0.], [1., 0., 0.], [1., 0., 0.], [2., 0., 0.]], &[0.5, 0.5]),
            4 => (2, &[[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [2., 2., 0.]], &[0.5]),
            5 => (1, &[[0., 0., 0.], [1., 0., 0.], [5., 0., 0.], [6., 0., 0.]], &[0.5, 0.5]),
            _ => (1, &[[0., 0., 0.], [1e-6, 0., 0.], [1e-6, 1e-6, 0.]], &[0.5]),
        };
        let mut knots = vec![0.; degree + 1];
        knots.extend(middle);
        knots.extend(vec![1.; degree + 1]);
        let controls = points.iter().enumerate().map(|(i, &[x, y, z])| {
            if case == 6 {
                let w = [1., 0.7, 1.][i];
                CPoint::new(w * x, w * y, w * z, w)
            } else {
                CPoint::new(x, y, z, NOW)
            }
        }).collect();
        let spline = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, degree, knots).unwrap(), 3, false);
        observe(&k, &spline, None, &format!("spline-interior-knot-{case}"), 0.5);
    }

    let net = [0., 1. / 3., 2. / 3., 1., 2., 3., 4.].into_iter()
        .map(|x| vec![CPoint::new(x, 0., 0., NOW), CPoint::new(x + 1., 2., 0., NOW)]).collect::<Vec<_>>();
    let u = [0., 0., 0., 0., 1., 1., 1., 2., 2., 2., 2.];
    let v = [0., 0., 2., 2.];
    let surface = Surface::from(BSplineSurface::from_data(6, 1, 3, 1, 10, 3, &net, &u, &v).unwrap());
    for case in 0..4 {
        let shift = if case == 1 { 0.3 } else { 0. };
        let mut points = [[7. / 6. + shift, 0.2], [1. + shift, 1.45], [0.9 + shift, 1.7]];
        let joint = if case == 3 { 0.5 } else { 2.5 };
        if case == 3 { points.reverse(); }
        let controls = points.into_iter().map(|[u, v]| CPoint::new(u, v, NOZ, NOW)).collect();
        let trim = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 1, vec![0., 0., joint, 3., 3.]).unwrap(), 2, false);
        observe(&k, &trim, (case != 2).then_some(&surface), &format!("spline-trim-knot-{case}"), joint);
    }
    capture_speed_validity(&k);
    capture_curvature_validity(&k);
    capture_trim_image_radius(&k);
    capture_coincident_spans(&k);
    capture_tangent_ends();
}

fn capture_coincident_spans(k: &Kernel) {
    for case in 0..7 {
        let gap = match case { 0 | 3 => 0., 1 => 1e-6, 2 => 1.01e-6, _ => 0.5e-6 };
        let xs = if case == 3 { [0.; 4] } else { [-1., 0., gap, 1.] };
        let (dim, scale) = match case { 5 => (2, 4.), 6 => (2, 0.25), _ => (3, 1.) };
        let controls = xs.into_iter().enumerate().map(|(i, x)| {
            let w = if case == 4 { [1., 0.5, 2., 1.][i] } else { NOW };
            CPoint::new(if case == 4 { x * w } else { x }, 0., if dim == 2 { NOZ } else { 0. }, w)
        }).collect();
        let knots = vec![0., 0., 0.25, 0.75, 1., 1.];
        let spline = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 1, knots).unwrap(), dim, false);
        let plane = Surface::from(Plane::new(Point3::ZERO, Vec3::X, Vec3::Y, Vec2::new(scale, 1.),
            &Extent2d::from_bounds(-2., -2., 2., 2.)));
        let mut reports = AssertArray::new();
        spline.assert_valid_on(k, Some(&mut reports), true, ObjectKey(1), (dim == 2).then_some(&plane)).unwrap();
        let has_pole = reports.reports().iter().any(|r| r.test_index == 15);
        super::row(&format!("spline-coincident-controls-{case}"), vec![f64::from(has_pole)]);
    }
}

fn capture_trim_image_radius(k: &Kernel) {
    // The trim is (0.5 + 0.4 s², v). The surface removes the u excursion,
    // leaving (0.5, v, bulge s²) where s = 200(v - 0.205).
    for (case, bulge, on_surface) in [(0, 0.002, true), (1, 0.4, true), (2, 0.002, false)] {
        let net = [0., 1.].map(|u| vec![
            CPoint::new(u - 0.4, 0.2, bulge, NOW),
            CPoint::new(u + 0.4, 0.205, -bulge, NOW),
            CPoint::new(u - 0.4, 0.21, bulge, NOW),
        ]).to_vec();
        let surface = Surface::from(BSplineSurface::from_data(1, 2, 1, 2, 3, 5, &net,
            &[0., 0., 1., 1.], &[0.2, 0.2, 0.2, 0.21, 0.21, 0.21]).unwrap());
        let controls = [(0.9, 0.2), (0.1, 0.205), (0.9, 0.21)].into_iter()
            .map(|(u, v)| CPoint::new(u, v, NOZ, NOW)).collect();
        let trim = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 2, vec![0., 0., 0., 1., 1., 1.]).unwrap(), 2, false);
        let mut reports = AssertArray::new();
        trim.assert_valid_on(k, Some(&mut reports), true, ObjectKey(1), on_surface.then_some(&surface)).unwrap();
        let issue = reports.reports().iter().find(|r| r.test_index == 13);
        super::row(&format!("spline-trim-image-radius-{case}"), issue.map_or_else(|| vec![0., 0., 0.],
            |r| vec![1., r.owner_param.x, r.value]));
    }
}

fn capture_curvature_validity(k: &Kernel) {
    let plane_domain = Extent2d::from_bounds(-2., -2., 2., 2.);
    let plane = Surface::from(Plane::new(Point3::ZERO, Vec3::X, Vec3::Y, Vec2::new(4., 0.5), &plane_domain));
    for case in 0..9 {
        let (mut points, degree) = match case {
            3 => (vec![[0., 0.], [0.2, 0.], [0.5, 0.], [1., 0.]], 3),
            4 | 5 | 7 | 8 => (vec![[0., 0.], [0., 0.], [1. / 3., 0.], [1., 1.]], 3),
            _ => {
                let dy = if case == 1 { 1. } else { 0.01 };
                (vec![[1., 0.], [-1., dy / 2.], [1., dy]], 2)
            }
        };
        let mut knots = vec![0.; degree + 1];
        if matches!(case, 7 | 8) {
            points = insert_cubic_knot(&points, 5e-5);
            knots.push(if case == 7 { 5e-5 } else { 1. - 5e-5 });
        }
        knots.extend(vec![1.; degree + 1]);
        if matches!(case, 5 | 8) { points.reverse(); }
        let dimension = if case == 6 { 2 } else { 3 };
        let controls = points.into_iter().enumerate().map(|(i, [x, y])| {
            let z = if dimension == 2 { NOZ } else { 0. };
            if case == 2 {
                let w = [1., 0.6, 1.][i];
                CPoint::new(x * w, y * w, z, w)
            } else {
                CPoint::new(x, y, z, NOW)
            }
        }).collect();
        let spline = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, degree, knots).unwrap(), dimension, false);
        let mut reports = AssertArray::new();
        spline.assert_valid_on(k, Some(&mut reports), true, ObjectKey(1), (case == 6).then_some(&plane)).unwrap();
        let failure = reports.reports().iter().find(|report| report.test_index == if dimension == 2 { 13 } else { 14 });
        let row = failure.map_or_else(|| vec![0., 0., 0., 0.],
            |report| vec![1., report.owner_param.x, report.value, report.tol3d]);
        super::row(&format!("spline-small-radius-{case}"), row);
    }
}

fn capture_tangent_ends() {
    let mut kernel = Kernel::default();
    for case in 0..2 {
        let rays: &[[f64; 2]] = if case == 0 { &[[1., 0.]] } else { &[[1., 0.], [-1., 0.]] };
        let cycle = (0..rays.len() as u32).collect::<Vec<_>>();
        let mut rec = joined_sheet_fixture::joined_sheets(rays, &cycle);
        let joint = 5e-6;
        let knots = vec![0., 0., 0., 0., joint, 1., 1., 1., 1.];
        rec.edges[0].curve = Curve::Spline { knots: knots.clone(),
            points: insert_cubic_knot(&[[0., 0., 0.], [0., 0., 0.], [0.2, 0., 0.5], [0., 0., 1.]], joint) };
        for (i, face) in rec.faces.iter_mut().enumerate() {
            face.domain = [[0., 1.], [-0.4, 1.]];
            let Loop::Edges { edges } = &mut face.loops[0] else { unreachable!() };
            edges[0].pcurve = Curve2::Spline { knots: knots.clone(),
                points: insert_cubic_knot(&[[0., 0.], [0., 0.], [0.5, if i == 0 { 0.2 } else { -0.2 }], [1., 0.]], joint) };
        }
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &rec, true).unwrap();
        let e = order.edges[0];
        let uses = body.edge(e).unwrap().edgeuses.clone();
        let interval = Extent1d::from_min_max(0., 1.);
        for (i, &face) in order.faces.iter().enumerate() {
            let use_ = uses.iter().copied().find(|&eu| {
                solidcore::topology::edgeuse::p1::face(&body, eu).unwrap() == Some(face) &&
                    solidcore::topology::edgeuse::p1::orientation(&body, eu).unwrap() ==
                        solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType::Same
            }).unwrap();
            let Loop::Edges { edges } = &rec.faces[i].loops[0] else { unreachable!() };
            let mut trim = uv_trim(&solidcore_convert::curve2(&edges[0].pcurve), &interval, [1., 1.]).unwrap();
            trim.set_owner(Some(body.owner_identity(EntityRef::Edgeuse(use_))), None);
            body.edgeuse_mut(use_).unwrap().uv_trim_curve = Some(trim);
        }
        let result = check_brep(&mut kernel, &mut body, CheckLevel::Level0).unwrap();
        assert!(result.assert_valid.is_some(), "tangent radius case {case} failed preflight");
        let key = (20001_u64 << 32) | u64::from(e.index());
        let radius_issue = result.reports.reports().iter().any(|r| r.reporter == Some(ObjectKey(key)) && r.test_index == 14);
        super::row(&format!("brep-edge-radius-tangent-end-{case}"), vec![f64::from(radius_issue)]);
    }
}

fn insert_cubic_knot<const N: usize>(points: &[[f64; N]], t: f64) -> Vec<[f64; N]> {
    let mut refined = vec![points[0]];
    for pair in points.windows(2) {
        refined.push(std::array::from_fn(|axis| (1. - t) * pair[0][axis] + t * pair[1][axis]));
    }
    refined.push(points[3]);
    refined
}

fn capture_speed_validity(k: &Kernel) {
    for case in 0..9 {
        let (mut points, knots, dimension) = match case {
            3 => (vec![[0., 0.], [0., 0.], [1., 0.]], vec![0., 0., 0., 1., 1., 1.], 3),
            5 => (vec![[0.37 * 0.37, 0.], [0.37 * 0.37 - 0.37, 0.], [0.63 * 0.63, 0.]],
                vec![3., 3., 3., 7., 7., 7.], 3),
            6 => (vec![[3., 0.], [2., 0.], [1., 0.], [-1., 0.], [1., 0.]],
                vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.], 3),
            _ => {
                let dy = match case { 1 | 8 => 1e-5, 2 => 1e-2, _ => 0. };
                (vec![[1., 0.], [-1., dy / 2.], [1., dy]], vec![0., 0., 0., 1., 1., 1.],
                    if case == 8 { 2 } else { 3 })
            }
        };
        if case == 7 {
            for p in &mut points { p[0] *= 1e-6; }
        }
        let controls = points.into_iter().enumerate().map(|(i, [x, y])| {
            let z = if dimension == 2 { NOZ } else { 0. };
            if matches!(case, 4 | 8) {
                let w = [1., 0.6, 1.][i];
                CPoint::new(x * w, y * w, z, w)
            } else {
                CPoint::new(x, y, z, NOW)
            }
        }).collect();
        let spline = BSplineCurve::from_nurb(crv_basic::Curve::new(controls, 2, knots).unwrap(), dimension, false);
        let mut reports = AssertArray::new();
        spline.assert_valid(k, Some(&mut reports), true, ObjectKey(1)).unwrap();
        let failure = reports.reports().iter().find(|report| report.test_index == if dimension == 2 { 11 } else { 12 });
        let row = failure.map_or_else(|| vec![0., 0., 0., 0.],
            |report| vec![1., report.owner_param.x, report.value, report.tol3d]);
        super::row(&format!("spline-low-speed-{case}"), row);
    }
}

fn observe(k: &Kernel, spline: &BSplineCurve, surface: Option<&Surface>, name: &str, joint: f64) {
    let mut reports = AssertArray::new();
    spline.assert_valid_on(k, Some(&mut reports), true, ObjectKey(1), surface).unwrap();
    let result = reports.reports().iter().find(|r| matches!(r.test_index, 2 | 5 | 6 | 7 | 8));
    let mut row = vec![0., joint, 0., 0.];
    if let Some(issue) = result {
        row[0] = issue.test_index as f64;
        if issue.test_index != 2 { row[1] = issue.owner_param.x; }
        if matches!(issue.test_index, 7 | 8) { row[2] = issue.value; }
        if matches!(issue.test_index, 5 | 6) {
            let velocity = spline.evaluate(joint, 1, false, false).unwrap()[1].length();
            row[3] = f64::from(velocity < 1e-12);
        }
    }
    super::row(name, row);
}
