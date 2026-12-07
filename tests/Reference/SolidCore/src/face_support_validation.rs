use solidcore::{
    Kernel,
    geom::extent2d::Extent2d,
    math::{EFF_ZERO, EFF_ZERO_DEG},
    topology::brep::validation::{CheckLevel, check_brep},
};
use solidcore_record::brep::Surface;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut results = Vec::new();
    for case in 0..12 {
        let mut record = super::face_loop_validation::make_face(12);
        let points = match case {
            6 => [[[0.; 3]; 2]; 2],
            7 => [[[0.; 3]; 2], [[10., 0., 0.]; 2]],
            8 => [[[0.; 3], [10., 1e-6, 0.]], [[10., 0., 0.], [20., 1e-6, 0.]]],
            9 | 10 => [[[0.; 3], [0., 2e-8, 0.]], [[2e-8, 0., 0.], [2e-8, 2e-8, 0.]]],
            11 => [[[1e10, 0., 0.], [1e10, 2., 0.]], [[1e10 + 2., 0., 0.], [1e10 + 2., 2., 0.]]],
            _ => [[[0.; 3], [0., 10., 0.]], [[10., 0., 0.], [10., 10., 0.]]],
        };
        let knots = vec![0., 0., 10., 10.];
        record.faces[0].domain = [[0., 10.], [0., 10.]];
        record.faces[0].surface = if matches!(case, 9 | 10) {
            let mut homogeneous = Vec::new();
            for (i, row) in points.into_iter().enumerate() {
                homogeneous.push(row.into_iter().enumerate().map(|(j, [x, y, z])| {
                    let w = if i == j { 1. } else { 0.8 };
                    [x * w, y * w, z * w, w]
                }).collect());
            }
            Surface::RationalSpline { u_knots: knots.clone(), v_knots: knots, homogeneous }
        } else {
            Surface::Spline { u_knots: knots.clone(), v_knots: knots, points: points.map(Vec::from).to_vec() }
        };
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true).unwrap();
        let domain = match case {
            1 => [2., 2., 8., 9.],
            2 => [-0.001, 0., 10., 10.],
            3 => [-0.5e-12, 0., 10., 10.],
            4 => [0., 0., 0.5e-12, 10.],
            5 => [0.; 4],
            10 => [0.1, 0.1, 9.9, 9.9],
            _ => [0., 0., 10., 10.],
        };
        let [u0, v0, u1, v1] = domain;
        let domain = Extent2d::from_bounds(u0, v0, u1, v1);
        let face = body.face_mut(order.faces[0]).unwrap();
        face.uv_domain = domain;
        face.tolerance = 1e-7;
        let surface = face.surface.as_ref().unwrap();
        let natural = surface.natural_uv_domain_with_nurb(&kernel).unwrap();
        let outside = !domain.is_contained_by(&natural, EFF_ZERO);
        let small = !(domain.x_length() > EFF_ZERO && domain.y_length() > EFF_ZERO);
        let distance = face.tolerance / 4.;
        let point = !outside && surface.is_degenerate_point(&kernel, distance, Some(&domain)).unwrap();
        let curve = !outside && surface.is_degenerate_curve(&kernel, EFF_ZERO_DEG, Some(&domain), distance).unwrap();
        if matches!(case, 0 | 2 | 3) {
            let check = check_brep(&mut kernel, &mut body, CheckLevel::Level0).unwrap();
            if outside {
                assert!(check.pointer_reports.reports().iter().any(|r| r.test_index == 11 && !r.ok));
            } else {
                assert!(check.assert_valid.is_some(), "face check skipped for case {case}");
                let reports = check.reports.reports();
                let fails = |test| reports.iter().any(|r| r.reporting_type == 16002 && r.test_index == test && !r.ok);
                assert_eq!((outside, small, point, curve), (fails(2) || fails(23), fails(22), fails(27), fails(28)));
            }
        }
        results.extend([f64::from(outside), f64::from(small), f64::from(point), f64::from(curve)]);
    }
    super::row("brep-face-support-validation", results);
    run_control_net(&mut kernel);
    run_base_geometry(&mut kernel);
    run_analytic_geometry(&mut kernel);
    run_parameterization(&kernel);
    run_affine_geometry(&kernel);
    run_parallel_tangents(&kernel);
    run_extrusion_parameterization(&kernel);
    run_extrusion_orientation(&kernel);
    run_angular_extrusion_validation(&kernel);
    run_mapped_extrusions(&kernel);
    run_hyperbolic_extrusions(&kernel);
    run_mapped_extrusion_validation(&kernel);
}

fn run_control_net(kernel: &mut Kernel) {
    use solidcore::{
        Point3,
        geom::assert_array::{AssertArray, ObjectKey, labels::B_SPLINE_SURFACE_TYPE},
        surface::surface::assert_valid::{
            grid_has_non_monotonic_points_to_rounding, has_internal_pole,
        },
    };
    const BEZIER: &[f64] = &[0., 0., 0., 1., 1., 1.];
    const SIMPLE: &[f64] = &[0., 0., 0., 0.5, 1., 1., 1.];
    const BREAK: &[f64] = &[0., 0., 0., 0.5, 0.5, 0.5, 1., 1., 1.];
    for case in 0..7 {
        let fixed = if case < 3 { SIMPLE } else { BREAK };
        let count = fixed.len() - 3;
        let mut values = Vec::new();
        for along_u in [true, false] {
            let mut points = vec![[0.; 3]; count * 3];
            for i in 0..count {
                for j in 0..3 {
                    let collapse = match case {
                        1 => i == 1 || i == 2,
                        2 => (i == 1 || i == 2) && (i != 2 || j != 0),
                        4 => i == 2,
                        5 => i == 3,
                        _ => false,
                    };
                    let point = if collapse { [1.5, 1., 0.] } else { [if case == 6 && i == 4 { 3. } else { i as f64 }, j as f64, 0.] };
                    points[if along_u { 3 * i + j } else { count * j + i }] = point;
                }
            }
            let (u, v) = if along_u { (fixed, BEZIER) } else { (BEZIER, fixed) };
            let (surface, part) = spline(u, v, 2, 2, &points);
            values.push(f64::from(has_internal_pole(kernel, &surface, &part, 1e-6).unwrap()));
        }
        super::row(&format!("spline-surface-control-pole-{case}"), values);
    }

    for (case, (line, closed)) in [
        ([0., 1., 2., 3.], false),
        ([0., 1., 2., 0.], false),
        ([0., 1., 1. + f64::EPSILON, 0.], false),
        ([8192., 8192. + 8192. * f64::EPSILON, 8192., 8192. + 8192. * f64::EPSILON], false),
        ([0., 1., 2., 3.], true),
    ].into_iter().enumerate() {
        let other = [0., 1., 2., 3.];
        let r: Vec<_> = line.into_iter().map(|x| Point3::new(x, 0., 0.))
            .chain(other.into_iter().map(|x| Point3::new(x, 1., 0.))).collect();
        let c: Vec<_> = line.into_iter().zip(other)
            .flat_map(|(a, b)| [Point3::new(a, 0., 0.), Point3::new(b, 1., 0.)]).collect();
        super::row(&format!("spline-surface-control-grid-{case}"), [
            f64::from(grid_has_non_monotonic_points_to_rounding(&r, 4, false, closed).unwrap()),
            f64::from(grid_has_non_monotonic_points_to_rounding(&c, 2, closed, false).unwrap()),
        ]);
    }

    let knots = [0., 0., 0., 0., 10., 10., 10., 10.];
    for case in 0..4 {
        let mut points = Vec::new();
        for i in 0..4 {
            for j in 0..4 {
                let point = [i as f64 * 10. / 3., j as f64 * 10. / 3., 0.];
                points.push(match case {
                    1 if i == 2 && (j == 1 || j == 2) => [0.5, point[1], 0.],
                    2 if i == 1 => [0.; 3],
                    3 if i == 2 => [0.; 3],
                    _ => point,
                });
            }
        }
        let (surface, _) = spline(&knots, &knots, 3, 3, &points);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1)).unwrap();
        let issue = |test| f64::from(reports.reports().iter()
            .any(|r| r.reporting_type == B_SPLINE_SURFACE_TYPE && r.test_index == test && !r.ok));
        let mut row = vec![issue(2), issue(3), issue(5)];
        if case < 2 {
            let mut record = super::face_loop_validation::make_face(12);
            record.faces[0].domain = [[0., 10.], [0., 10.]];
            record.faces[0].surface = Surface::Spline { u_knots: knots.to_vec(), v_knots: knots.to_vec(),
                points: points.chunks(4).map(<[_]>::to_vec).collect() };
            let mut body = solidcore_convert::brep::to_kernel_body(kernel, &record, true).unwrap();
            let check = check_brep(kernel, &mut body, CheckLevel::Level0).unwrap();
            row.push(f64::from(check.assert_valid.is_some()));
            row.push(f64::from(check.failures().any(|r| r.reporting_type == B_SPLINE_SURFACE_TYPE && r.test_index == 5)));
        }
        super::row(&format!("spline-surface-control-net-{case}"), row);
    }
}

fn run_base_geometry(kernel: &mut Kernel) {
    use solidcore::geom::assert_array::{AssertArray, ObjectKey, labels::SURFACE_TYPE};

    let unit = [0., 0., 1., 1.];
    let simple = [0., 0., 0.5, 1., 1.];
    for case in 0..10 {
        let (u, degree, points): (&[f64], usize, &[[f64; 3]]) = match case {
            1 => (&unit, 1, &[[0., 0., 0.], [1., 0.005, 0.], [1., 0., 0.], [1., 2., 0.2]]),
            2 => (&unit, 1, &[[0.; 3]; 4]),
            3 => (&unit, 1, &[[0.; 3], [0.; 3], [1., 0., 0.], [1., 0., 0.]]),
            4 => (&simple, 1, &[[0., 0., 0.], [0., 1., 0.], [0.5, 0., 0.], [0.5, 1., 0.], [1., 0., 1.], [1., 1., 1.]]),
            5 => (&unit, 1, &[[0.; 3], [0.; 3], [1., 0., 0.], [1., 1., 0.]]),
            6 => (&unit, 1, &[[0.; 3], [0., 2e-6, 0.], [1., 0., 0.], [1., 1., 0.]]),
            7 => (&[0., 0., 0., 1., 1., 1.], 2, &[[0., 0., 0.], [2., 0., 0.], [0., 1., 0.], [2., 1., 0.], [1., 0., 0.], [3., 0., 0.]]),
            8 => (&[0., 0., 0., 0., 1., 1., 1., 1.], 3, &[[1., 0., 0.], [1., 1., 0.], [1., 0., 1.], [1., 1., 1.],
                [1., 0., -1.], [1., 1., -1.], [1., 0., 0.], [1., 1., 0.]]),
            9 => (&[0., 0., 0., 0., 1., 1., 1., 1.], 3, &[[1., 0., 0.], [1., 1., 0.], [2., 0., 1.], [2., 1., 1.],
                [2., 0., -1.], [2., 1., -1.], [1., 0., 0.], [1., 1., 0.]]),
            _ => (&unit, 1, &[[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]]),
        };
        let (surface, _) = spline(u, &unit, degree, 1, points);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1)).unwrap();
        super::row(&format!("spline-surface-base-geometry-{case}"), (1..=6).map(|test| {
            f64::from(reports.reports().iter().any(|r| r.reporting_type == SURFACE_TYPE && r.test_index == test && !r.ok))
        }));
    }
    for case in 0..2 {
        let mut record = super::face_loop_validation::make_face(12);
        record.faces[0].domain = [[0., 10.], [0., 10.]];
        record.faces[0].surface = Surface::Spline {
            u_knots: vec![0., 0., 10., 12., 12.], v_knots: vec![0., 0., 10., 10.],
            points: vec![vec![[0., 0., 0.], [0., 10., 0.]], vec![[10., 0., 0.], [10., 10., 0.]],
                vec![[12., 0., case as f64], [12., 10., case as f64]]],
        };
        let mut body = solidcore_convert::brep::to_kernel_body(kernel, &record, true).unwrap();
        let report = check_brep(kernel, &mut body, CheckLevel::Level0).unwrap();
        super::row(&format!("brep-spline-surface-base-geometry-{case}"), [
            f64::from(report.assert_valid.is_some()), f64::from(report.is_valid()),
            f64::from(report.failures().any(|r| r.reporting_type == SURFACE_TYPE && r.test_index == 4)),
        ]);
    }
}

fn spline(ku: &[f64], kv: &[f64], degree_u: usize, degree_v: usize, points: &[[f64; 3]])
    -> (solidcore::surface::surface::Surface, solidcore::nurbs::b_spline_surface::BSplineSurface)
{
    use solidcore::nurbs::{
        b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as NlSurface,
    };
    let nv = kv.len() - degree_v - 1;
    let net = points.chunks(nv).map(|row| row.iter().map(|&[x, y, z]| CPoint::new(x, y, z, NOW)).collect()).collect();
    let spline = NlSurface::new(net, degree_u, degree_v, ku.to_vec(), kv.to_vec()).unwrap();
    (solidcore::surface::surface::Surface::from(BSplineSurface::from_nurb(spline.clone(), false)),
        BSplineSurface::from_nurb(spline, false))
}

fn run_analytic_geometry(kernel: &mut Kernel) {
    use solidcore::{
        Vec3,
        geom::assert_array::{
            AssertArray, ObjectKey, labels::{CONE_TYPE, CYLINDER_TYPE, SPHERE_TYPE, TORUS_TYPE},
        },
        surface::{
            cone::Cone, sphere::{Sphere, SphereOptions},
            surface::{Surface as KernelSurface, assert_valid::LEVEL_GIVEN}, torus::{Torus, TorusOptions},
        },
    };
    let report = |surface: KernelSurface, class, tests: &[u64], label: &str, case| {
        let mut reports = AssertArray::new();
        // A cylinder wider than a turn has no native spline form. Its own analytic
        // checks can still report its invalid angular bounds.
        let level = if class == CYLINDER_TYPE { LEVEL_GIVEN } else { 0 };
        let checked = surface.assert_valid(kernel, Some(&mut reports), level, ObjectKey(1));
        let no_form = checked.is_err();
        if let Err(error) = checked {
            assert!(label == "sphere" && case == 4 && format!("{error:?}").contains("NoNurbsForm"),
                "{label} {case}: {error:?}");
        }
        super::row(&format!("analytic-surface-geometry-{label}-{case}"), tests.iter().map(|&test| {
            reports.reports().iter().filter(|r| r.reporting_type == class && r.test_index == test && !r.ok).count() as f64
        }).chain([f64::from(no_form)]));
    };
    for (case, (min, max)) in [
        (0., 360.), (350., 400.), (-400., -20.), (0., 360.00005), (0., 360.0002),
    ].into_iter().enumerate() {
        let cylinder = Cone::new_cylinder_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, 2., min, max, 3., false, false, false);
        report(KernelSurface::from(cylinder), CYLINDER_TYPE, &[1, 2], "cylinder", case);
    }
    for (case, (bottom, top)) in [(2., 1.), (2., 0.), (2., -1.), (-1., 2.), (-2., -1.)].into_iter().enumerate() {
        let cone = Cone::new_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, bottom, top, 0., 360., 3., false, false, false);
        report(KernelSurface::from(cone), CONE_TYPE, &[0, 6], "cone", case);
    }
    let factory_kernel = Kernel::default();
    for (case, (u_max, v_min, v_max)) in [
        (360., -90., 90.), (360., -100., 80.), (360., 0., 100.), (360., -95., 95.),
        (400., -90., 90.), (360., -90.00005, 90.),
    ].into_iter().enumerate() {
        let sphere = Sphere::new(&factory_kernel, Vec3::ZERO, Vec3::X, Vec3::Y,
            Extent2d::from_bounds(0., v_min, u_max, v_max), 2.,
            SphereOptions { swap_uv: false, inside_out: false, circle_nurb: None }).unwrap();
        report(KernelSurface::from(sphere), SPHERE_TYPE, &[2, 3, 4, 5], "sphere", case);
    }
    for (case, (major, minor, min, max)) in [
        (5., 1., 0., 360.), (5., 1., 0., 400.), (1., 2., 0., 360.), (1., 2., -120., 120.),
        (1., 2., -135., -105.), (1., 2., 105., 135.), (2., 2., 0., 360.), (-1., 2., 0., 30.),
    ].into_iter().enumerate() {
        let torus = Torus::new(&factory_kernel, Vec3::ZERO, Vec3::X, Vec3::Y,
            Extent2d::from_bounds(0., min, 360., max), major, minor,
            TorusOptions { swap_uv: false, inside_out: false, circle_nurb: None }).unwrap();
        report(KernelSurface::from(torus), TORUS_TYPE, &[0, 1, 3, 4, 5], "torus", case);
    }
}

fn run_parameterization(kernel: &Kernel) {
    use solidcore::{
        Point2, Vec3,
        geom::assert_array::{
            AssertArray, ObjectKey, labels::{CONE_TYPE, SURF_OF_REVOLUTION_TYPE},
        },
        nurbs::b_spline_curve::p2::ControlPointForm,
        surface::{cone::Cone, surface::Surface as KernelSurface},
    };
    for case in 0..5 {
        let (top, height) = if case == 4 { (3.65, 1.3e-5) } else { (1., 3.) };
        let bottom = if case == 4 { 1. } else { 2. };
        let mut cone = Cone::new_bounded(Vec3::ZERO, Vec3::X, Vec3::Y, bottom, top, 0., 360., height, false, false, false);
        cone.make_nurb(kernel).unwrap();
        if (1..=3).contains(&case) {
            let base = cone.base_mut();
            let net = base.control_point_net().unwrap();
            for u in 0..net.u_count {
                for v in 0..net.v_count {
                    let reverse = case == 3;
                    let src_u = if reverse { net.u_count - 1 - u } else { u };
                    let index = src_u * net.v_count + v;
                    let offset = if case == 1 || (case == 2 && u != 0 && u + 1 != net.u_count) {
                        0.01 * Vec3::X
                    } else {
                        Vec3::ZERO
                    };
                    base.set_control_point(ControlPointForm::EuclideanRational, u, v,
                        net.points[index] + offset, net.weights[index]).unwrap();
                }
            }
        }
        let step = Point2::new(360. * 0.4567, height * 0.7654);
        let uv = cone.convert_uv_from_step_to_nurbs(kernel, step).unwrap();
        let expected = cone.evaluate_step_point(step).unwrap();
        let actual = cone.base_mut().evaluate_point(uv).unwrap();
        let sweep_gap = actual.distance(expected);
        let surface = KernelSurface::from(cone);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1)).unwrap();
        let failed = |class, test| reports.reports().iter()
            .any(|r| !r.ok && r.reporting_type == class && r.test_index == test);
        super::row(&format!("analytic-surface-parameterization-{case}"), [
            f64::from(failed(SURF_OF_REVOLUTION_TYPE, 3) || failed(SURF_OF_REVOLUTION_TYPE, 10)),
            f64::from(failed(SURF_OF_REVOLUTION_TYPE, 8)),
            f64::from(failed(CONE_TYPE, 3)),
            f64::from(failed(CONE_TYPE, 5)),
            sweep_gap,
        ]);
    }
}

fn run_affine_geometry(kernel: &Kernel) {
    use solidcore::{
        Vec2, Vec3,
        geom::{
            assert_array::{AssertArray, ObjectKey, labels::{AXIS2_PLACEMENT_TYPE, PLANE_TYPE, SURF_OF_EXTRUSION_TYPE}},
            axis2_placement::Axis2Placement,
        },
        surface::{
            plane::Plane, surface::{Surface as KernelSurface, assert_valid::{LEVEL_GIVEN, axis2_placement_assert_valid}},
        },
    };
    for (case, (x, y)) in [
        (Vec3::X, Vec3::Y),
        (Vec3::X, Vec3::new(0.01, 1., 0.)),
        (2. * Vec3::X, 0.5 * Vec3::Y),
        (Vec3::ZERO, Vec3::ZERO),
        ((1. + 2e-13) * Vec3::X, Vec3::Y),
        ((1. + 1e-12) * Vec3::X, Vec3::Y),
        (Vec3::Y, Vec3::X),
    ].into_iter().enumerate() {
        let frame = Axis2Placement::from_stored(Vec3::ZERO, x, y);
        let mut reports = AssertArray::new();
        axis2_placement_assert_valid(&frame, Some(&mut reports), ObjectKey(1)).unwrap();
        super::row(&format!("frame-axis-validation-{case}"), (0..3).map(|test| {
            f64::from(reports.reports().iter().any(|r| r.reporting_type == AXIS2_PLACEMENT_TYPE && r.test_index == test && !r.ok))
        }));
    }

    for case in 0..8 {
        let (origin, x, y, su, sv) = match case {
            1 => (Vec3::new(10., -3., 4.), Vec3::Y, Vec3::Z, 2., 0.5),
            4 => (Vec3::ZERO, Vec3::X, Vec3::Y, 2.5e-13, 1.),
            5 => (Vec3::ZERO, Vec3::X, Vec3::Y, 1., 2.5e-13),
            _ => (Vec3::ZERO, Vec3::X, Vec3::Y, 1., 1.),
        };
        let domain = Extent2d::from_bounds(0., 0., if case == 2 { 0. } else { 2. }, if case == 3 { 0. } else { 3. });
        let uv_scale = Vec2::new(su, sv);
        let mut plane = Plane::new(origin, x, y, uv_scale, &domain);
        if case < 2 || case >= 6 {
            plane.make_nurb().unwrap();
        }
        let surface = KernelSurface::from(plane);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), LEVEL_GIVEN, ObjectKey(1)).unwrap();
        let mut flags: Vec<_> = (0..6).map(|test| {
            f64::from(reports.reports().iter().any(|r| r.reporting_type == PLANE_TYPE && r.test_index == test && !r.ok))
        }).collect();
        if case >= 6 {
            // Compare a separate candidate NURB with the analytic plane using the
            // same natural-domain corners and scaled tolerances as the plane check.
            let candidate_domain = if case == 7 { Extent2d::from_bounds(0., 0., 1., 3.) } else { domain };
            let candidate_origin = if case == 6 { origin + 0.001 * Vec3::Z } else { origin };
            let mut candidate = Plane::new(candidate_origin, x, y, uv_scale, &candidate_domain);
            candidate.make_nurb().unwrap();
            let bounds = candidate.natural_uv_domain();
            flags[2] = f64::from(!bounds.are_equal(&domain, 1e-12));
            flags[5] = f64::from([bounds.min(), bounds.max()].into_iter().any(|uv| {
                let p = surface.evaluate_step_point(kernel, uv).unwrap();
                p.distance(candidate.base().evaluate_point(uv).unwrap()) >= 1e-12 * (1. + p.max_dimension())
            }));
        }
        super::row(&format!("plane-surface-validation-{case}"), flags);
    }

    use solidcore::{
        curve::curve::Curve,
        nurbs::{
            b_spline_curve::{BSplineCurve, p2::ControlPointForm},
            crv_basic::Curve as NlCurve, math::{CPoint, NOW},
        },
        surface::surf_of_extrusion::SurfOfExtrusion,
    };
    for case in 0..7 {
        let direction = match case {
            2 => 4e-13 * Vec3::Z,
            3 => Vec3::X,
            4 => -Vec3::X,
            _ => Vec3::Z,
        };
        let generator = NlCurve::new(vec![CPoint::new(0., 0., 0., NOW), CPoint::new(2., 0., 0., NOW)],
            1, vec![0., 0., 1., 1.]).unwrap();
        let mut extrusion = SurfOfExtrusion::new(kernel, Curve::from(BSplineCurve::from_nurb(generator, 3, false)),
            Vec3::ZERO, direction, Extent2d::from_bounds(0., 0., 1., if case == 1 { 0. } else { 2. }), false).unwrap();
        if case == 0 || case >= 5 {
            extrusion.make_nurb(kernel).unwrap();
            if case >= 5 {
                let base = extrusion.base_mut();
                let net = base.control_point_net().unwrap();
                let delta = if case == 5 { 0.5e-6 } else { 2e-6 };
                for u in 0..net.u_count {
                    for v in 0..net.v_count {
                        let point = net.points[u * net.v_count + v] + delta * Vec3::Y;
                        base.set_control_point(ControlPointForm::NonRational, u, v, point, 1.).unwrap();
                    }
                }
            }
        }
        let surface = KernelSurface::from(extrusion);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), LEVEL_GIVEN, ObjectKey(1))
            .unwrap_or_else(|err| panic!("extrusion {case}: {err:?}"));
        super::row(&format!("linear-extrusion-validation-{case}"), [1, 2, 3, 14, 6].into_iter().map(|test| {
            f64::from(reports.reports().iter().any(|r| r.reporting_type == SURF_OF_EXTRUSION_TYPE && r.test_index == test && !r.ok))
        }));
    }
}

fn run_parallel_tangents(kernel: &Kernel) {
    use solidcore::{
        Vec3,
        curve::curve::{Curve, p2::CurvePropertyType, p7::PropertyAnalysisOptions},
        geom::{
            assert_array::{AssertArray, ObjectKey, labels::SURF_OF_EXTRUSION_TYPE},
            solution_array::{ObjectKind, SolutionObject, SolutionType},
        },
        nurbs::{
            b_spline_curve::BSplineCurve, crv_basic::Curve as NlCurve, math::{CPoint, NOW},
        },
        surface::{surf_of_extrusion::SurfOfExtrusion, surface::Surface as KernelSurface},
    };
    #[derive(Clone, Copy, PartialEq)]
    struct CurveHandle;
    impl SolutionObject for CurveHandle {
        fn kind(&self) -> ObjectKind { ObjectKind::Curve }
    }
    let make_curve = |case| {
        let ordinary = [CPoint::new(0., 0., 0., NOW), CPoint::new(1., 1., 0., NOW), CPoint::new(2., 0., 0., NOW)];
        let weight = std::f64::consts::FRAC_1_SQRT_2;
        let (degree, points) = match case {
            3 => (2, vec![CPoint::new(1., 0., 0., 1.),
                CPoint::new(weight, weight, 0., weight), CPoint::new(0., 1., 0., 1.)]),
            4 => (2, vec![ordinary[0], ordinary[1], CPoint::new(2., 0., 2., NOW)]),
            5 => (1, vec![ordinary[0], ordinary[2]]),
            6 => (3, vec![ordinary[0], CPoint::new(1., -0.5, 0.25, NOW),
                CPoint::new(2., -0.5, 0., NOW), CPoint::new(3., 0., 0.25, NOW)]),
            7 => (3, vec![ordinary[0], CPoint::new(1., 0.1875, 0., NOW),
                CPoint::new(2., -0.125, 0., NOW), CPoint::new(3., 0.0625, 0., NOW)]),
            _ => (2, ordinary.to_vec()),
        };
        let mut knots = vec![0.; degree + 1];
        knots.extend(vec![1.; degree + 1]);
        Curve::from(BSplineCurve::from_nurb(NlCurve::new(points, degree, knots).unwrap(), 3, false))
    };
    for case in 0..8 {
        let curve = make_curve(case);
        let axis = match case {
            1 => -Vec3::X,
            2 => Vec3::Z,
            3 => Vec3::new(-1., 1., 0.),
            _ => Vec3::X,
        };
        let options = PropertyAnalysisOptions::<CurveHandle> {
            property_value: Some(0.), opt_vectors: &[axis], want_comb: false, handle: None,
        };
        let found = curve.global_property_analysis(kernel, &curve.natural_interval(), CurvePropertyType::ParallelToVector,
            1e-8, &options).unwrap_or_else(|err| panic!("parallel tangents {case}: {err:?}"));
        let mut row = Vec::new();
        for item in found.solutions.as_slice() {
            let start = item.start.param(0).unwrap();
            let end = if item.solution_type == SolutionType::RangeOfValues { item.end.param(0).unwrap() } else { start };
            row.extend([start, end]);
        }
        super::row(&format!("curve-parallel-tangents-{case}"), [row.len() as f64 / 2.].into_iter().chain(row));
    }
    for (case, sweep) in [Vec3::X, -Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
        let source = make_curve(0);
        let surface = KernelSurface::from(SurfOfExtrusion::new(kernel, source, Vec3::ZERO, sweep,
            Extent2d::from_bounds(0., 0., 1., 2.), false).unwrap());
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1)).unwrap();
        super::row(&format!("extrusion-profile-tangency-{case}"), [f64::from(reports.reports().iter().any(|r| {
            r.reporting_type == SURF_OF_EXTRUSION_TYPE && matches!(r.test_index, 21 | 23) && !r.ok
        }))]);
    }
}

fn run_extrusion_parameterization(kernel: &Kernel) {
    use solidcore::{
        Point2, Vec3,
        curve::{curve::Curve, hermite_curve::HermiteCurve},
        geom::assert_array::{AssertArray, ObjectKey, labels::SURF_OF_EXTRUSION_TYPE},
        nurbs::{
            b_spline_curve::BSplineCurve, b_spline_surface::SurfParamType,
            crv_basic::Curve as NlCurve, math::{CPoint, NOW},
        },
        surface::{surf_of_extrusion::SurfOfExtrusion, surface::Surface as KernelSurface},
    };
    let domain = Extent2d::from_bounds(0., -0.5, 1., 2.);
    let make_curve = |points, degree, knots| {
        Curve::from(BSplineCurve::from_nurb(NlCurve::new(points, degree, knots).unwrap(), 3, false))
    };
    let findings = |surface: &KernelSurface, tests: &[u64]| {
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1)).unwrap();
        tests.iter().map(|&test| f64::from(reports.reports().iter().any(|r| {
            r.reporting_type == SURF_OF_EXTRUSION_TYPE && r.test_index == test && !r.ok
        }))).collect::<Vec<_>>()
    };
    for case in 0..6 {
        let generator = make_curve(vec![
            CPoint::new(0., 0., 0., NOW), CPoint::new(1., 1., 0., NOW),
            CPoint::new(2., 1., 0., NOW), CPoint::new(3., 0., 0., NOW),
        ], 2, vec![0., 0., 0., 0.4, 1., 1., 1.]);
        let swap_uv = case == 5;
        let mut extrusion = SurfOfExtrusion::new(kernel, generator, Vec3::ZERO, Vec3::Z, domain, swap_uv).unwrap();
        extrusion.make_nurb(kernel).unwrap();
        let base = extrusion.base_mut();
        match case {
            1 => base.insert_knots(SurfParamType::U, &[0.7]).unwrap(),
            2 => base.insert_knots(SurfParamType::V, &[0.75]).unwrap(),
            3 => base.insert_knots(SurfParamType::U, &[0.4]).unwrap(),
            4 => base.degree_elevate(SurfParamType::U, 3).unwrap(),
            5 => base.insert_knots(SurfParamType::V, &[0.7]).unwrap(),
            _ => {}
        }
        let surface = KernelSurface::from(extrusion);
        super::row(&format!("extrusion-profile-layout-{case}"), findings(&surface, &[25, 6]));
    }
    for case in 0..3 {
        let generator = if case < 2 {
            let curve = HermiteCurve::new(Vec3::ZERO, Vec3::new(2., 4., 0.),
                Vec3::new(2., 0., 0.), Vec3::new(2., -4., 0.), 3);
            let points = curve.bezier_points().map(|p| CPoint::new(p.x, p.y, p.z, NOW));
            make_curve(points.to_vec(), 3, vec![0., 0., 0., 0., 1., 1., 1., 1.])
        } else {
            make_curve(vec![CPoint::new(0., 0., 0., 1.), CPoint::new(2., 2., 0., 2.),
                CPoint::new(8., 0., 0., 4.)], 2, vec![0., 0., 0., 1., 1., 1.])
        };
        let direction = if case == 1 { Vec3::X } else { Vec3::Z };
        let mut extrusion = SurfOfExtrusion::new(kernel, generator, Vec3::ZERO, direction, domain, false).unwrap();
        extrusion.make_nurb(kernel).unwrap();
        let jet = extrusion.evaluate_step(kernel, Point2::new(0.37, 0.75), 1, 1).unwrap();
        let surface = KernelSurface::from(extrusion);
        let mut row = findings(&surface, &[21, 25, 6]);
        for index in [0, 2, 1] {
            let vector = jet[index];
            row.extend([vector.x, vector.y, vector.z]);
        }
        super::row(&format!("extrusion-exact-profile-{case}"), row);
    }
}

fn run_extrusion_orientation(kernel: &Kernel) {
    use solidcore::{
        Vec3,
        curve::curve::Curve,
        nurbs::{
            b_spline_curve::{BSplineCurve, BoundingBoxRequest},
            crv_basic::Curve as NlCurve, math::{CPoint, NOW},
        },
        surface::surf_of_extrusion::SurfOfExtrusion,
    };
    for case in 0..12 {
        let a = CPoint::new(0., 0., 0., NOW);
        let b = CPoint::new(1., 1., 0., NOW);
        let c = CPoint::new(2., 0., 0., NOW);
        let weight = std::f64::consts::FRAC_1_SQRT_2;
        let (degree, points) = match case {
            4 => (3, vec![a, b, CPoint::new(1., 0., 1., NOW), c]),
            5 => (1, vec![a, c]),
            6 => (3, vec![a, c, c, a]),
            9 => (2, vec![CPoint::new(1., 0., 0., 1.), CPoint::new(weight, weight, 0., weight), CPoint::new(0., 1., 0., 1.)]),
            10 => (1, vec![a, b, CPoint::new(1., 0., 1., NOW), c, CPoint::new(2., -1., 2., NOW),
                CPoint::new(3., -1., 1., NOW), CPoint::new(3., 1., 2., NOW), CPoint::new(4., 0., 1., NOW)]),
            11 => (2, vec![a, a, a]),
            _ => (2, vec![a, b, c]),
        };
        let mut knots = vec![0.; degree + 1];
        knots.extend((1..=(points.len() - degree - 1)).map(|i| i as f64 / (points.len() - degree) as f64));
        knots.extend(vec![1.; degree + 1]);
        let generator = BSplineCurve::from_nurb(NlCurve::new(points, degree, knots).unwrap(), 3, false);
        let box_ = generator.calculate_bounding_box(&generator.natural_interval(),
            BoundingBoxRequest { normal: false, pseudo: true, polar: false }).unwrap().pseudo.unwrap();
        let direction = match case {
            1 => -Vec3::Z,
            2 => Vec3::new(0., 1., 1.),
            3 => Vec3::Y,
            5 => Vec3::X,
            7 => Vec3::new(1e-7, 0., 1.),
            8 => Vec3::new(5e-12, 0., 1.),
            _ => Vec3::Z,
        };
        let start = generator.evaluate_point(0.).unwrap();
        let extrusion = SurfOfExtrusion::new(kernel, Curve::from(generator), start, direction,
            Extent2d::from_bounds(0., 0., 1., 2.), false).unwrap_or_else(|err| panic!("extrusion orientation {case}: {err:?}"));
        let mut row = vec![extrusion.orientation() as u8 as f64];
        for vector in [extrusion.curve_point(), extrusion.curve_vec()].into_iter().chain(box_.basis().iter().copied()) {
            row.extend([vector.x, vector.y, vector.z]);
        }
        for interval in box_.intervals() {
            row.extend([interval.min(), interval.max()]);
        }
        super::row(&format!("extrusion-profile-orientation-{case}"), row);
    }
}

fn run_angular_extrusion_validation(kernel: &Kernel) {
    use solidcore::{
        Vec3,
        curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
        geom::{
            assert_array::{AssertArray, ObjectKey, labels::SURF_OF_EXTRUSION_TYPE},
            extent1d::Extent1d,
        },
        surface::{surf_of_extrusion::SurfOfExtrusion, surface::Surface as KernelSurface},
    };
    for case in 0..11 {
        let (start, end, radius_x, radius_y, direction) = match case {
            0 => (0., 360., 2., 2., Vec3::X),
            1 => (0., 360., 2., 2., Vec3::Z),
            2 => (0., 360., 4., 1., Vec3::X),
            3 => (0., 30., 4., 1., Vec3::new(1., 1., 0.)),
            4 | 6 => (60., 120., 4., 1., Vec3::X),
            5 => (330., 390., 2., 2., Vec3::Y),
            7 => (0., 360., 4., 1., Vec3::new(1., 0., 1.)),
            8 => (0., 360., 4., 1., Vec3::new(1e-7, 0., 1.)),
            9 => (0., 360., 4., 1., Vec3::new(5e-12, 0., 1.)),
            _ => (20., 35., 4., 1., Vec3::new(-2., 1., 0.)),
        };
        let angles = Extent1d::from_min_max(start, end);
        let options = EllipseOptions::default();
        let curve = if radius_x == radius_y {
            Ellipse::new_circle(kernel, Vec3::ZERO, Vec3::X, Vec3::Y, angles, radius_x, &options)
        } else {
            Ellipse::new(kernel, Vec3::ZERO, Vec3::X, Vec3::Y, angles, radius_x, radius_y, &options)
        };
        let curve = Curve::from(curve.unwrap());
        let origin = curve.evaluate_step_point(kernel, start).unwrap();
        let extrusion = SurfOfExtrusion::new(kernel, curve, origin, direction,
            Extent2d::from_bounds(start, 0., end, 2.), false).unwrap_or_else(|err| panic!("angular extrusion {case}: {err:?}"));
        let orientation = extrusion.orientation() as u8 as f64;
        let surface = KernelSurface::from(extrusion);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1))
            .unwrap_or_else(|err| panic!("angular extrusion validation {case}: {err:?}"));
        let tangent = reports.reports().iter().any(|r| {
            r.reporting_type == SURF_OF_EXTRUSION_TYPE && r.test_index == 21 && !r.ok
        });
        super::row(&format!("extrusion-angular-validation-{case}"), [orientation, f64::from(tangent)]);
    }
}

fn run_mapped_extrusions(kernel: &Kernel) {
    use solidcore::{
        Point2, Vec3,
        curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
        geom::extent1d::Extent1d,
        nurbs::{
            b_spline_curve::BSplineCurve, crv_basic::Curve as NlCurve, math::{CPoint, NOW},
        },
        surface::surf_of_extrusion::SurfOfExtrusion,
    };
    for case in 0..6 {
        let (start, end, x_radius, y_radius) = match case {
            0 => (0., 360., 2., 2.),
            1 => (20., 150., 4., 1.),
            2 => (330., 390., 2., 2.),
            3 => (0., 1., 0., 0.),
            4 => (10., 305., 4., 1.),
            _ => (60., 120., 4., 1.),
        };
        let angles = Extent1d::from_min_max(start, end);
        let curve = if case == 3 {
            let points = vec![CPoint::new(0., 0., 0., NOW), CPoint::new(2., 1., 0., NOW)];
            let line = NlCurve::new(points, 1, vec![0., 0., 1., 1.]).unwrap();
            Curve::from(BSplineCurve::from_nurb(line, 3, false))
        } else {
            let (center, x_axis, y_axis) = if case == 4 {
                (Vec3::new(10., -3., 8.), Vec3::Y, Vec3::Z)
            } else {
                (Vec3::ZERO, Vec3::X, Vec3::Y)
            };
            Curve::from(Ellipse::new(kernel, center, x_axis, y_axis, angles, x_radius, y_radius,
                &EllipseOptions::default()).unwrap())
        };
        let sweep = Vec3::new(0.25, -0.75, 2.);
        let translation = Extent1d::from_min_max(-0.75, 2.5);
        let origin = curve.evaluate_step_point(kernel, start).unwrap();
        let swap = matches!(case, 1 | 3 | 5);
        let domain = Extent2d::from_bounds(start, translation.min(), end, translation.max());
        let mut extrusion = SurfOfExtrusion::new(kernel, curve, origin, sweep, domain, swap).unwrap();
        extrusion.make_nurb(kernel).unwrap_or_else(|err| panic!("mapped extrusion {case}: {err:?}"));
        let mut row = Vec::new();
        for (fraction, axial) in [(0., 0.), (0.13, 0.33), (0.37, 0.61), (0.72, 0.21), (1., 1.)] {
            let uv = Point2::new(angles.evaluate(fraction), translation.evaluate(axial));
            let mapped = extrusion.convert_uv_from_step_to_nurbs(kernel, uv).unwrap();
            let back = extrusion.convert_uv_from_nurbs_to_step(kernel, mapped).unwrap();
            let native = extrusion.evaluate_step(kernel, uv, 0, 0).unwrap()[0];
            let spline = extrusion.base().evaluate_point(mapped).unwrap();
            let axial_coordinate = if swap { mapped.x } else { mapped.y };
            row.extend([uv.x, uv.y, back.x, back.y, axial_coordinate, native.x, native.y, native.z, native.distance(spline)]);
        }
        super::row(&format!("extrusion-mapped-spline-{case}"), row);
    }
}

fn run_hyperbolic_extrusions(kernel: &Kernel) {
    use solidcore::{
        Point2, Vec3,
        curve::{curve::Curve, hyperbola::Hyperbola},
        geom::{
            assert_array::{AssertArray, ObjectKey, labels::SURF_OF_EXTRUSION_TYPE},
            extent1d::Extent1d,
        },
        surface::{surf_of_extrusion::SurfOfExtrusion, surface::Surface as KernelSurface},
    };
    let (a, b) = (1.3, 0.65);
    for case in 0..5 {
        let (start, end, direction) = match case {
            0 => (-1.5, 1.5, Vec3::Y),
            1 => (-0.6, 0.9, Vec3::Z),
            2 => (-1.45, -0.2, Vec3::Y),
            3 => (-0.9, 0.6, Vec3::new(0.25, -0.75, 2.)),
            _ => (0.1, 0.9, Vec3::new(a * 0.4_f64.sinh(), b * 0.4_f64.cosh(), 0.)),
        };
        let (center, x_axis, y_axis) = if case == 3 {
            (Vec3::new(4., -7., 2.), Vec3::Y, -Vec3::Z)
        } else {
            (Vec3::ZERO, Vec3::X, Vec3::Y)
        };
        let profile = Extent1d::from_min_max(start, end);
        let curve = Curve::from(Hyperbola::new(center, x_axis, y_axis, profile, a, b, 3));
        let origin = curve.evaluate_step_point(kernel, start).unwrap();
        let domain = Extent2d::from_bounds(start, -0.4, end, 2.);
        let swap = case == 1 || case == 3;
        let mut extrusion = SurfOfExtrusion::new(kernel, curve, origin, direction, domain, swap).unwrap();
        extrusion.make_nurb(kernel).unwrap_or_else(|err| panic!("hyperbolic extrusion {case}: {err:?}"));
        let mut row = vec![extrusion.orientation() as u8 as f64];
        let mut observed = Vec::new();
        for (fraction, v) in [(0., -0.4), (0.14, 0.54), (0.35, 0.86), (0.61, 1.25), (1., 2.)] {
            let u = profile.evaluate(fraction);
            let uv = Point2::new(u, v);
            let exact = extrusion.evaluate_step(kernel, uv, 0, 0).unwrap()[0];
            let identity = extrusion.convert_uv_from_step_to_nurbs(kernel, uv).unwrap();
            let identity_gap = exact.distance(extrusion.base().evaluate_point(identity).unwrap());
            let point_at = |parameter| extrusion.base().evaluate_point(if swap {
                Point2::new(v, parameter)
            } else {
                Point2::new(parameter, v)
            }).unwrap();
            // Isolate the corresponding spline parameter independently by its monotonic local Y coordinate.
            let mut lo = start;
            let mut hi = end;
            let target = exact.dot(y_axis);
            for _ in 0..64 {
                let middle = (lo + hi) * 0.5;
                if point_at(middle).dot(y_axis) < target { lo = middle; } else { hi = middle; }
            }
            let mapped = if fraction == 0. { start } else if fraction == 1. { end } else { (lo + hi) * 0.5 };
            observed.extend([u, v, if swap { identity.y } else { identity.x }, mapped,
                exact.x, exact.y, exact.z, exact.distance(point_at(mapped)), identity_gap]);
        }
        let surface = KernelSurface::from(extrusion);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1))
            .unwrap_or_else(|err| panic!("hyperbolic extrusion validation {case}: {err:?}"));
        for test in [21, 6] {
            row.push(f64::from(reports.reports().iter().any(|r| {
                r.reporting_type == SURF_OF_EXTRUSION_TYPE && r.test_index == test && !r.ok
            })));
        }
        row.extend(observed);
        super::row(&format!("extrusion-hyperbolic-{case}"), row);
    }
}

fn run_mapped_extrusion_validation(kernel: &Kernel) {
    use solidcore::{
        Vec3,
        curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
        geom::{
            assert_array::{AssertArray, ObjectKey, labels::SURF_OF_EXTRUSION_TYPE},
            extent1d::Extent1d,
        },
        nurbs::{b_spline_curve::p2::ControlPointForm, b_spline_surface::SurfParamType},
        surface::{surf_of_extrusion::SurfOfExtrusion, surface::Surface as KernelSurface},
    };
    for case in 0..8 {
        let (start, end, rx, ry) = match case {
            0 => (0., 360., 2., 2.),
            7 => (330., 390., 2., 2.),
            _ => (20., 150., 4., 1.),
        };
        let angles = Extent1d::from_min_max(start, end);
        let curve = Curve::from(Ellipse::new(kernel, Vec3::ZERO, Vec3::X, Vec3::Y, angles, rx, ry,
            &EllipseOptions::default()).unwrap());
        let anchor = curve.evaluate_step_point(kernel, start).unwrap();
        let swap = matches!(case, 1 | 3 | 4 | 5 | 6);
        let domain = Extent2d::from_bounds(start, -0.4, end, 2.);
        let mut extrusion = SurfOfExtrusion::new(kernel, curve, anchor, Vec3::new(0.25, -0.75, 2.), domain, swap).unwrap();
        extrusion.make_nurb(kernel).unwrap();
        let base = extrusion.base_mut();
        if matches!(case, 4..=6) {
            let profile = base.natural_uv_domain().v_interval();
            let (axis, parameter) = if case == 5 { (SurfParamType::U, 0.3) } else { (SurfParamType::V, profile.evaluate(0.42)) };
            base.insert_knots(axis, &[parameter]).unwrap();
        }
        let shift = match case {
            2 => 0.5e-6,
            3 | 6 => 2e-6,
            _ => 0.,
        };
        if shift != 0. {
            let controls = base.control_point_net().unwrap();
            for u in 0..controls.u_count {
                for v in 0..controls.v_count {
                    let index = u * controls.v_count + v;
                    base.set_control_point(ControlPointForm::EuclideanRational, u, v,
                        controls.points[index] + shift * Vec3::Z, controls.weights[index]).unwrap();
                }
            }
        }
        let mut maximum = 0.0_f64;
        for i in 0..4 {
            for j in 0..4 {
                let uv = domain.evaluate(i as f64 / 3., j as f64 / 3.);
                let mapped = extrusion.convert_uv_from_step_to_nurbs(kernel, uv).unwrap();
                let exact = extrusion.evaluate_step(kernel, uv, 0, 0).unwrap()[0];
                maximum = maximum.max(exact.distance(extrusion.base().evaluate_point(mapped).unwrap()));
            }
        }
        let surface = KernelSurface::from(extrusion);
        let mut reports = AssertArray::new();
        surface.assert_valid(kernel, Some(&mut reports), 0, ObjectKey(1)).unwrap();
        let flags = [25, 5, 6].into_iter().map(|test| f64::from(reports.reports().iter().any(|r| {
            r.reporting_type == SURF_OF_EXTRUSION_TYPE && r.test_index == test && !r.ok
        })));
        super::row(&format!("extrusion-mapped-validation-{case}"), flags.chain([maximum]));
    }
}
