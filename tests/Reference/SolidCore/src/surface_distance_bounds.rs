// Replays the distance certificates from query/distance_bound.rs.
use solidcore::{
    blend::fillet_section::section::GnSectionFsg,
    curve::curve::Curve,
    eval::{Curve as EvalCurve, Frame, Surface as EvalSurface, sphere as sphere_certificate},
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, vector2d::Vec2, vector3d::Vec3},
    nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, math::CPoint, srf_basic::Surface as NurbSurface},
    primitive::api_primitives::{create_box, create_sphere},
    prism::{extrude::extrude_region, profile::{Loop2, Region2, Seg2}},
    query::{api_queries::face_bounding_box, distance_bound::{face_distance_lower_bound, surface_distance_lower_bound}},
    surface::{
        ball_patch::BallPatch, cone::Cone, face_surface::face_surface, plane::Plane,
        procedural_blend::{BlendDefinitionInput, ProceduralBlend}, sphere::Sphere,
        surf_of_extrusion::p1::SurfOfExtrusion, surf_of_revolution::p1::SurfOfRevolution,
        surface::{Surface, SurfaceKind}, torus::{Torus, TorusOptions},
    },
    Kernel, Point3, math::Point2,
};
use std::error::Error;

fn spline(rows: Vec<Vec<CPoint>>, degree_u: usize, knots_u: Vec<f64>) -> Result<Surface, Box<dyn Error>> {
    Ok(Surface::from(BSplineSurface::from_nurb(
        NurbSurface::new(rows, degree_u, 1, knots_u, vec![0., 0., 1., 1.])?, false,
    )))
}

fn homogeneous(x: f64, y: f64, z: f64, w: f64) -> CPoint {
    CPoint::new(x * w, y * w, z * w, w)
}

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let linear_knots = vec![0., 0., 1., 1.];
    let plane_rows = [0., 10.].into_iter()
        .map(|y| [0., 10.].into_iter().map(|z| homogeneous(10., y, z, 1.)).collect()).collect();
    let plane = spline(plane_rows, 1, linear_knots.clone())?;
    let half = Extent2d::from_bounds(0., 0., 0.5, 1.);
    let point = Point3::new(15., 9., 9.);
    let target = 41.0_f64.sqrt() * (1. - 1e-9);
    let whole = surface_distance_lower_bound(&k, &plane, None, point, 4.)?;
    let part = surface_distance_lower_bound(&k, &plane, Some(&half), point, target)?;
    println!("clipped-plane\t{whole:.17e}\t{part:.17e}\t{target:.17e}");

    let sheet = 2.0_f64.powi(24);
    let weights = [[0.5, 0.75], [0.625, 0.875]];
    let sheet_rows = (0..2).map(|i| (0..2).map(|j| homogeneous(
        sheet + 2. * i as f64 - 1., -sheet + 2. * j as f64 - 1., sheet, weights[i][j],
    )).collect()).collect();
    let rational = spline(sheet_rows, 1, linear_knots.clone())?;
    let point = Point3::new(sheet, -sheet, sheet + 0.125);
    let bound = surface_distance_lower_bound(&k, &rational, None, point, 0.0625)?;
    println!("far-rational-sheet\t{bound:.17e}");

    let rows = [(0., 0.), (1., 2.), (3., -1.), (4., 0.5)].into_iter()
        .map(|(x, z)| vec![homogeneous(x, 0., z, 1.), homogeneous(x, 2., z + 0.3, 1.)]).collect();
    let multi_span = spline(rows, 2, vec![0., 0., 0., 0.5, 1., 1., 1.])?;
    let point = Point3::new(2., 1., 4.);
    let mut sampled = f64::INFINITY;
    for i in 0..=400 {
        for j in 0..=40 {
            let uv = Vec2::new(f64::from(i) / 400., f64::from(j) / 40.);
            sampled = sampled.min(multi_span.evaluate_point(&k, uv)?.distance(point));
        }
    }
    let target = sampled * (1. - 1e-4);
    let initial = surface_distance_lower_bound(&k, &multi_span, None, point, 0.)?;
    let bound = surface_distance_lower_bound(&k, &multi_span, None, point, target)?;
    println!("multi-span\t{initial:.17e}\t{bound:.17e}\t{target:.17e}\t{sampled:.17e}");

    let w = std::f64::consts::FRAC_1_SQRT_2;
    let rows = [(3., 0., 1.), (3., 3., w), (0., 3., 1.)].into_iter()
        .map(|(x, y, w)| vec![homogeneous(x, y, 0., w), homogeneous(x, y, 10., w)]).collect();
    let quarter_cylinder = spline(rows, 2, vec![0., 0., 0., 1., 1., 1.])?;
    let point = Point3::new(0., 0., 5.);
    let target = 3. * (1. - 1e-12);
    let initial = surface_distance_lower_bound(&k, &quarter_cylinder, None, point, 0.)?;
    let refined = surface_distance_lower_bound(&k, &quarter_cylinder, None, point, target)?;
    println!("cylinder-cap\t{initial:.17e}\t{refined:.17e}\t{target:.17e}");
    face_bounds(&mut Kernel::default())?;
    definition_bounds(&k)?;
    analytic_surfaces(&k)?;
    wrapped_spline(&k)?;
    ball_patches(&k)
}

fn ball_patches(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let center = Point3::new(1., 2., 3.);
    let radius = 2.;
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let circle = [(1., 0., 1.), (1., 1., w), (0., 1., 1.)];
    let knots = [0., 0., 0., 1., 1., 1.];
    for inward in [false, true] {
        let mut sweep = circle;
        if inward {
            sweep.reverse();
        }
        let rows: Vec<Vec<CPoint>> = sweep.into_iter().map(|(ux, uy, uw)| circle.into_iter().map(|(vx, vz, vw)|
            homogeneous(center.x + radius * ux * vx, center.y + radius * uy * vx, center.z + radius * vz, uw * vw),
        ).collect()).collect();
        let net = BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 2, knots.to_vec(), knots.to_vec())?, false);
        let patch = BallPatch::create_certified(&net, center, radius)?;
        let sign = if inward { -1. } else { 1. };
        let offset = patch.create_offset_surface(k, 0.5)?;
        let key = if inward { "ball-patch-inward" } else { "ball-patch-outward" };
        print!("{key}\t{:.17e}\t{}\t{}\t{}", offset.radius(),
            u8::from(patch.offset_collapses(k, -2. * sign, 0.)),
            u8::from(patch.offset_collapses(k, -1.9 * sign, 0.125)),
            u8::from(patch.create_offset_surface(k, -2. * sign).is_err()));
        print_ball_jet(&offset, Vec2::new(0.23, 0.41))?;

        if !inward {
            let span = Extent2d::from_bounds(0.5, 0., 1., 1.);
            let exact = (13. - 6. * 2.0_f64.sqrt()).sqrt();
            let target = exact - 1e-6;
            let lower = surface_distance_lower_bound(k, &Surface::from(patch.clone()), Some(&span),
                Point3::new(4., 2., 3.), target)?;
            println!("ball-patch-clipped\t{lower:.17e}\t{target:.17e}");

            let mut moved = patch;
            let axis = Axis2Placement::new(Vec3::new(5., -1., 3.), Vec3::Y, -Vec3::X);
            let refused = moved.clone().transform(&axis, Some(Vec3::new(2., 1., 2.))).is_err();
            moved.transform(&axis, Some(Vec3::new(2., 2., 2.)))?;
            let p = moved.centre();
            print!("ball-patch-transform\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}",
                p.x, p.y, p.z, moved.radius(), u8::from(refused));
            print_ball_jet(&moved, Vec2::new(0.23, 0.41))?;

            // WR-697 certifies the same sphere after knot insertion and an offset close to collapse.
            let mut refined = net.copy();
            refined.insert_knots(solidcore::nurbs::b_spline_surface::SurfParamType::U, &[0.3, 0.7])?;
            let refined_patch = BallPatch::create_certified(&refined, center, radius)?;
            let small = refined_patch.create_offset_surface(k, -1.999)?;
            let certified = BallPatch::is_on_sphere(small.net(), center, small.radius(),
                solidcore::surface::ball_patch::ON_SPHERE_REL_TOL)?;
            print!("ball-patch-near-collapse\t{:.17e}\t{}", small.radius(), u8::from(certified));
            print_ball_jet(&small, Vec2::new(0.23, 0.41))?;

            let wrong_radius = BallPatch::create_certified(&net, center, radius + 1e-9).is_err();
            let wrong_center = BallPatch::create_certified(&net, Point3::new(1. + 1e-9, 2., 3.), radius).is_err();
            println!("ball-patch-refusals\t{}\t{}", u8::from(wrong_radius), u8::from(wrong_center));
            ball_patch_boundaries(k, &net, center, radius)?;
        }
    }
    Ok(())
}

fn print_ball_jet(patch: &BallPatch, uv: Vec2) -> Result<(), Box<dyn Error>> {
    let jet = patch.net().evaluate(uv, 1, 1, Default::default())?;
    for value in [jet[0][0], jet[1][0], jet[0][1]] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", value.x, value.y, value.z);
    }
    println!();
    Ok(())
}

fn ball_patch_boundaries(k: &Kernel, net: &BSplineSurface, center: Point3, radius: f64) -> Result<(), Box<dyn Error>> {
    let c = [center.x, center.y, center.z];
    let far = [1e5, -7e4, 3e4];
    let quarter = |o: [f64; 3], shift: f64, sign: f64| {
        let w = sign * std::f64::consts::FRAC_1_SQRT_2;
        EvalCurve::RationalSpline {
            knots: vec![0., 0., 0., 1., 1., 1.],
            homogeneous: vec![
                [(o[0] + radius) * sign, o[1] * sign, o[2] * sign, sign],
                [(o[0] + radius + shift) * w, (o[1] + radius) * w, o[2] * w, w],
                [o[0] * sign, (o[1] + radius) * sign, o[2] * sign, sign],
            ],
        }
    };
    let analytic = EvalCurve::Circle {
        frame: Frame { origin: c, x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] }, radius,
    };
    for (key, o) in [("ball-boundary-near", c), ("ball-boundary-far", far)] {
        let chord = EvalCurve::Spline {
            knots: vec![0., 0., 1., 1.],
            points: vec![[o[0] + radius, o[1], o[2]], [o[0], o[1] + radius, o[2]]],
        };
        print!("{key}");
        for curve in [quarter(o, 0., 1.), quarter(o, 1e-7, 1.), chord, quarter(o, 0., -1.)] {
            let result = sphere_certificate::curve_on_sphere(&curve, o, radius, sphere_certificate::ON_SPHERE_REL_TOL);
            print!("\t{}", u8::from(result.is_ok()));
        }
        println!();
    }

    let spline = net.gw_nurb().ok_or("Missing ball patch form")?;
    let form = EvalSurface::RationalSpline {
        u_knots: spline.u_knots().to_vec(),
        v_knots: spline.v_knots().to_vec(),
        homogeneous: spline.rows().map(|row| row.iter().map(|p| [p.x, p.y, p.z, p.w]).collect()).collect(),
    };
    let label = EvalSurface::BallPatch { center: c, radius };
    let mismatched = EvalSurface::BallPatch { center: c, radius: radius + 1e-7 };
    let domain = [[0.2, 0.8], [0.25, 0.75]];
    let mut beyond = quarter(c, 0., 1.);
    if let EvalCurve::RationalSpline { knots, homogeneous } = &mut beyond {
        knots.pop();
        knots.extend([2.; 3]);
        homogeneous.extend([[c[0], c[1] + radius, c[2] + 1., 1.], [c[0], c[1] + radius, c[2] + 2., 1.]]);
    }
    print!("ball-boundary-adoption");
    for (definition, boundary) in [
        (&label, quarter(c, 0., 1.)),
        (&label, quarter(c, 1e-7, 1.)),
        (&label, analytic),
        (&mismatched, quarter(c, 0., 1.)),
        (&label, beyond),
    ] {
        let imported = face_surface(k, definition, Some(&form), domain, &[boundary])?;
        let range = imported.uv_domain;
        print!("\t{}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            u8::from(matches!(imported.surface.kind(), SurfaceKind::BallPatch(_))), u8::from(imported.trims),
            range.min().x, range.min().y, range.max().x, range.max().y);
    }
    println!();
    Ok(())
}

fn wrapped_spline(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let rows = [0., 4., 0.].into_iter()
        .map(|x| vec![homogeneous(x, 0., 0., 1.), homogeneous(x, 1., 0., 1.)]).collect();
    let surface = spline(rows, 1, vec![0., 0., 0.5, 1., 1.])?;
    let point = Point3::new(3., 0.5, 1.);
    let target = 5.84_f64.sqrt() - 1e-7;
    let mut lower = f64::INFINITY;
    for (from, to) in [(0.9, 1.), (0., 0.1)] {
        let domain = Extent2d::from_bounds(from, 0., to, 1.);
        lower = lower.min(surface_distance_lower_bound(k, &surface, Some(&domain), point, target)?);
    }
    let full = surface_distance_lower_bound(k, &surface, None, point, 1. - 1e-7)?;
    println!("wrapped-spline\t{lower:.17e}\t{target:.17e}\t{full:.17e}");
    Ok(())
}

fn analytic_surfaces(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let axis = Axis2Placement::new(Vec3::ZERO, Vec3::X, Vec3::Y);
    let cylinder = Surface::from(Cone::create_canonical(k, &axis, 2., 2., 4., false, false)?);
    let cone = Surface::from(Cone::create_canonical(k, &axis, 1., 3., 2., false, false)?);
    let sphere = Surface::from(Sphere::create_canonical(k, &axis, 2.)?);
    let torus = Surface::from(Torus::create_canonical(k, &axis, 3., 1., TorusOptions::default(), None)?);
    let generator = Curve::from(BSplineCurve::create_line_segment(3, Point3::ZERO, Point3::new(2., 0., 0.))?);
    let interval = generator.natural_interval();
    let domain = Extent2d::from_bounds(interval.min(), 0., interval.max(), 1.);
    let mut extrusion = SurfOfExtrusion::new(k, generator, Point3::ZERO, Vec3::Y, domain, false)?;
    extrusion.make_nurb(k)?;
    let generator = Curve::from(BSplineCurve::create_line_segment(
        3, Point3::new(2., 0., 0.), Point3::new(2., 0., 4.),
    )?);
    let revolution = SurfOfRevolution::create_canonical(k, generator.clone(), Point3::ZERO, Vec3::Z, false)?;
    let swapped = SurfOfRevolution::create_canonical(k, generator, Point3::ZERO, Vec3::Z, true)?;
    for (key, surface, point, exact) in [
        ("radial-cylinder", cylinder, Point3::new(3., 0., 2.), 1.),
        ("radial-cone", cone, Point3::new(3., 0., 0.25), 1.75 / 2.0_f64.sqrt()),
        ("radial-sphere", sphere, Point3::new(3., 4., 0.), 3.),
        ("radial-torus", torus, Point3::new(5., 0., 0.), 1.),
        ("swept-extrusion", Surface::from(extrusion), Point3::new(1., 0.5, 2.), 2.),
        ("swept-revolution", Surface::from(revolution), Point3::new(3., 0., 2.), 1.),
        ("swept-revolution-swapped", Surface::from(swapped), Point3::new(3., 0., 2.), 1.),
    ] {
        let target = exact * (1. - 1e-5);
        let lower = surface_distance_lower_bound(k, &surface, None, point, target)
            .map_err(|error| format!("{key}: {error:?}"))?;
        println!("{key}\t{lower:.17e}\t{target:.17e}");
    }
    Ok(())
}

fn face_bounds(k: &mut Kernel) -> Result<(), Box<dyn Error>> {
    let body = create_box(k, Point3::ZERO, 10., 10., 10.)?;
    let mut side = None;
    for &face in body.face_list() {
        let bounds = face_bounding_box(k, &body, face, true)?;
        if (bounds.min().x - 10.).abs() < 1e-9 && (bounds.max().x - 10.).abs() < 1e-9 {
            side = Some(face);
            break;
        }
    }
    let side = side.ok_or("Missing x = 10 face")?;
    for (key, point, exact) in [
        ("box-normal", Point3::new(15., 5., 5.), 5.),
        ("box-outside-edge", Point3::new(15., 25., 5.), 250.0_f64.sqrt()),
    ] {
        let target = exact * (1. - 1e-10);
        let lower = face_distance_lower_bound(k, &body, side, point, target)?;
        println!("{key}\t{lower:.17e}\t{target:.17e}");
    }

    let sphere = create_sphere(k, Point3::ZERO, 5.)?;
    let target = 2. * (1. - 1e-6);
    for (name, point) in [
        ("sphere-axis", Point3::new(7., 0., 0.)),
        ("sphere-oblique", Point3::new(2., 3., 6.)),
    ] {
        let mut lower = f64::INFINITY;
        for &face in sphere.face_list() {
            lower = lower.min(face_distance_lower_bound(k, &sphere, face, point, target)?);
        }
        println!("{name}\t{lower:.17e}\t{target:.17e}");
    }

    let frame = Frame { origin: [0., 0., 0.], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] };
    let circle = |radius, sweep| Loop2 { segs: vec![Seg2::Arc {
        center: Point2::new(0., 0.), radius, start: 0., sweep,
    }] };
    let profile = Region2 {
        outer: circle(2., std::f64::consts::TAU),
        holes: vec![circle(1., -std::f64::consts::TAU)],
    };
    let ring = extrude_region(k, &frame, &profile, 0., 1.).map_err(|error| format!("{error:?}"))?;
    let mut cap = None;
    for &face in ring.face_list() {
        let face_data = ring.face(face)?;
        let Some(surface) = face_data.surface.as_ref() else { continue };
        if matches!(surface.kind(), SurfaceKind::Plane(_)) &&
            (surface.evaluate_point(k, face_data.uv_domain.evaluate(0.5, 0.5))?.z - 1.).abs() < 1e-9 {
            cap = Some(face);
            break;
        }
    }
    let cap = cap.ok_or("Missing annular top face")?;
    for (name, point) in [
        ("annular-cap-hole", Point3::new(0., 0., 1.25)),
        ("annular-cap-material", Point3::new(1.5, 0., 1.25)),
    ] {
        let lower = face_distance_lower_bound(k, &ring, cap, point, 0.2)?;
        println!("{name}\t{lower:.17e}");
    }
    Ok(())
}

// Replays the far-plane and procedural-definition allowance in query/distance_bound.rs.
fn definition_bounds(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let far = 134_217_728_f64;
    let domain = Extent2d::from_bounds(far - 2., far - 2., far + 2., far + 2.);
    let plane = Surface::from(Plane::new(Point3::new(-far, -far, 3.), solidcore::geom::vector3d::Vec3::X,
        solidcore::geom::vector3d::Vec3::Y, Vec2::new(1., 1.), &domain));
    let target = 4.99999;
    let lower = surface_distance_lower_bound(k, &plane, None, Point3::new(0., 0., 8.), target)?;
    println!("far-affine-plane\t{lower:.17e}\t{target:.17e}");

    let o = Point3::ZERO;
    let (length, radius) = (10., 2.);
    let support_a = Surface::from(BSplineSurface::create_bilinear_surface(o, Point3::new(length, 0., 0.),
        Point3::new(0., 0., length), Point3::new(length, 0., length))?);
    let support_b = Surface::from(BSplineSurface::create_bilinear_surface(o, Point3::new(length, 0., 0.),
        Point3::new(0., length, 0.), Point3::new(length, length, 0.))?);
    let form = BSplineSurface::create_bilinear_surface(o, Point3::new(1., 0., 0.),
        Point3::new(0., 1., 0.), Point3::new(1., 1., 0.))?;
    let leader = BSplineCurve::create_line_segment(3, Point3::new(0., radius, radius), Point3::new(length, radius, radius))?;
    let seed = BSplineCurve::create_line_segment(3, Point3::new(0., radius / length, 0.), Point3::new(1., radius / length, 0.))?;
    let bound = 1e-3;
    let definition = BlendDefinitionInput {
        supports: [&support_a, &support_b],
        sides: [-1., 1.],
        offsets: [radius, radius],
        law: None,
        order: 2,
        thumbweight: 0.,
        leader: &leader,
        seeds: [&seed, &seed],
        bound,
        chamfer: None,
    };
    let blend = ProceduralBlend::create(k, &form, &definition, |n, w| GnSectionFsg::is_valid(n as usize, w))?;
    let d = surface_distance_lower_bound(k, &Surface::from(blend), None, Point3::new(0.5, 0.5, 1.), 0.99)?;
    println!("definition-slack\t{d:.17e}\t{bound:.17e}");
    Ok(())
}
