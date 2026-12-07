// Replays exact_pieces.rs and the small sphere sections in issue_396_small_loops.rs.
use solidcore::{
    Kernel,
    geom::{axis2_placement::Axis2Placement, extent2d::Extent2d, vector2d::Vec2, vector3d::Vec3},
    surface::{cone::Cone, plane::Plane, sphere::Sphere, surface::{Surface, SurfaceIntersection, SurfaceKind, TsectCurveType},
        torus::{Torus, TorusOptions}},
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as NurbSurface},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let k = Kernel::default();
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let sphere = Surface::from(Sphere::create_canonical(&k, &Axis2Placement::new(Vec3::ZERO, x, y), 5.)?);
    let d1 = sphere.natural_uv_domain_with_nurb(&k)?;
    for (name, center, u, v, limit) in [
        ("tilted", Vec3::new(-0.5, 0., 0.), Vec3::new(-0.3, 0., 1.), y, None),
        ("horizontal", Vec3::new(0., 0., 2.), x, y, None),
        ("quadrant", Vec3::new(0., 0., 2.), x, y, Some(Extent2d::from_points(Vec2::new(0., 0.), Vec2::new(10., 10.)))),
        ("twice", Vec3::new(1., 0., 0.), y, z, None),
        ("away", Vec3::new(0., 1., 0.), z, x, None),
    ] {
        let plane = Surface::from(Plane::create_canonical(&Axis2Placement::new(center, u, v))?);
        let d2 = match limit { Some(domain) => domain, None => plane.natural_uv_domain_with_nurb(&k)? };
        let mut hit = sphere.global_surface_intersect(&k, &d1, &plane, &d2, [true, true], Some(1e-6), None)?;
        hit.clip_exact_curves(&k, &sphere, &d1, &plane, &d2, 1e-6)?;
        write_pieces(&k, name, &hit)?;
    }
    for (name, center, radius, u, v, window) in [
        ("aligned", Vec3::new(0., 0., 6.), 5., x, y, None),
        ("shifted", Vec3::new(0., 0., 6.), 5., y, Vec3::new(-1., 0., 0.), None),
        ("off-axis", Vec3::new(3., 2., 1.), 4., y, z, None),
        ("window", Vec3::new(0., 0., 6.), 5., y, Vec3::new(-1., 0., 0.),
            Some(Extent2d::from_points(Vec2::new(0., 0.6), Vec2::new(0.55, 0.95)))),
    ] {
        let other = Surface::from(Sphere::create_canonical(&k, &Axis2Placement::new(center, u, v), radius)?);
        let d1 = window.unwrap_or(d1);
        let d2 = other.natural_uv_domain_with_nurb(&k)?;
        let mut hit = sphere.global_surface_intersect(&k, &d1, &other, &d2, [true, true], Some(1e-6), None)?;
        hit.clip_exact_curves(&k, &sphere, &d1, &other, &d2, 1e-6)?;
        write_pieces(&k, name, &hit)?;
    }
    let frame = |z| Axis2Placement::new(Vec3::new(0., 0., z), x, y);
    let semi = 70.0_f64.to_radians();
    let apex_radius = Vec3::new(-0.002 * semi.sin(), 0., -2. - 0.002 * semi.cos()).length();
    for (name, base_z, bottom, top, height, center_z, radius, tol) in [
        ("cylinder", 0., 2., 2., 12., 6., 5., 1e-6),
        ("frustum", 0., 2., 5., 12., 6., 5., 1e-6),
        ("frustum-upper", 6., 3.5, 5., 6., 6., 5., 1e-6),
        ("apex", 0., 0., semi.tan(), 1., 2., apex_radius, 1e-3),
    ] {
        let sphere = Surface::from(Sphere::create_canonical(&k, &frame(center_z), radius)?);
        let cone = Surface::from(Cone::create_canonical(&k, &frame(base_z), bottom, top, height, false, false)?);
        let a = sphere.natural_uv_domain_with_nurb(&k)?;
        let b = cone.natural_uv_domain_with_nurb(&k)?;
        let mut hit = sphere.global_surface_intersect(&k, &a, &cone, &b, [true, true], Some(tol), None)?;
        // WR-704 observes the exact classifier's apex point before constructing trims.
        if name != "apex" {
            hit.clip_exact_curves(&k, &sphere, &a, &cone, &b, tol)?;
        }
        let contacts = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        println!("{name}\t{}\t{contacts}", hit.curves_3d.len() - contacts);
        for (i, piece) in hit.curves_3d.iter().enumerate() {
            let interval = piece.natural_interval();
            let touching = hit.curve_types[i] == TsectCurveType::Touching;
            print!("{name}-{i}\t{}", u32::from(touching));
            for fraction in [0., 0.125, 0.25, 0.5, 0.75, 0.875, 1.] {
                let point = piece.evaluate_point(&k, interval.evaluate(fraction))?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
            }
            println!();
        }
    }
    for (label, r) in [("1e-3", 1e-3_f64), ("1e-4", 1e-4), ("1e-5", 1e-5), ("1e-7", 1e-7)] {
        let h = (1. - r * r).sqrt();
        let frame = |z| Axis2Placement::new(Vec3::new(0., 0., z), x, y);
        let a = Sphere::create_canonical(&k, &frame(0.), 1.)?;
        let b = Sphere::create_canonical(&k, &frame(2. * h), 1.)?;
        let c = Sphere::create_canonical(&k, &frame(h), 1.)?;
        let plane = Plane::create_canonical(&frame(0.))?;
        let (_, pair) = a.intersect_with_sphere(&k, &a.base().base().natural_uv_domain(), &b,
            &b.base().base().natural_uv_domain(), Some(1e-6))?;
        let (_, flat) = c.intersect_with_plane(&k, &c.base().base().natural_uv_domain(), &plane,
            &plane.natural_uv_domain(), Some(1e-6))?;
        write_loop(&k, &format!("tiny-spheres-{label}"), &pair)?;
        write_loop(&k, &format!("tiny-plane-{label}"), &flat)?;
    }
    cylinder_plane(&k, x, y, z)?;
    cone_plane(&k, x, y, z)?;
    torus_plane(&k, x, y, z)?;
    spline_plane(&k, x, y)?;
    plane_plane(&k, x, y, z)?;
    radial_pairs(&k, x, y)?;
    crossing_cylinders(&k, x, y, z)?;
    general_cylinders(&k, x, y, z)?;
    off_axis_sphere_radial(&k, x, y, z)?;
    noncoaxial_cone_pairs(&k, x, y, z)?;
    sphere_torus(&k, x, y, z)?;
    torus_radial(&k, x, y, z)?;
    coaxial_tori(&k, x, y, z)?;
    parallel_tori(&k, x, y, z)?;
    centered_tori(&k, x, y, z)?;
    spatial_tori(&k, x, y, z)?;
    spline_pairs(&k)?;
    wr75_quartic_circle(&k)?;
    wr75_steinmetz(&k)?;
    issue395_parallel_cylinders(&k)?;
    issue395_sphere_in_cylinder(&k)?;
    issue395_torus_plane(&k)?;
    issue395_local_contacts(&k)
}

fn quartic_circle_patch() -> Result<Surface, Box<dyn Error>> {
    let square = [4., 0., -4. / 3., 0., 4.];
    let fourth = [16., -16., 16., -16., 16.];
    let rows = (0..5).map(|i| (0..5).map(|j| {
        let z = fourth[i] + fourth[j] + 2. * square[i] * square[j] - 2. * (square[i] + square[j]) + 1.;
        CPoint::new(i as f64 - 2., j as f64 - 2., z, NOW)
    }).collect()).collect();
    let knots = [vec![0.; 5], vec![1.; 5]].concat();
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 4, 4, knots.clone(), knots)?, false)))
}

// Replays wr75_quartic_touching_a_plane_along_a_circle in wr75_ssi_tangent_curves.rs.
fn wr75_quartic_circle(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let surface = quartic_circle_patch()?;
    let uv = Extent2d::from_bounds(-3., -3., 3., 3.);
    let plane = Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &uv));
    let a = surface.natural_uv_domain_with_nurb(k)?;
    let b = plane.natural_uv_domain_with_nurb(k)?;
    let hit = surface.global_surface_intersect(k, &a, &plane, &b, [true, true],
        Some(solidcore::geom::tol::approx_tol3d(k, 1e-6)), None)?;
    let name = "spline-plane-wr75-quartic";
    println!("{name}\t{}\t{}", hit.curves_3d.len(), hit.curve_types.iter().filter(|&&t| t == TsectCurveType::Tangent).count());
    write_spatial_sections(k, name, &hit)
}

// Replays wr75_steinmetz_crossing_points_are_reported on the two rational splines.
fn wr75_steinmetz(k: &Kernel) -> Result<(), Box<dyn Error>> {
    fn cylinder(crossed: bool) -> Result<Surface, Box<dyn Error>> {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let circle = [
            (1., 0., 1.), (1., 1., w), (0., 1., 1.), (-1., 1., w), (-1., 0., 1.),
            (-1., -1., w), (0., -1., 1.), (1., -1., w), (1., 0., 1.),
        ];
        let rows = circle.into_iter().map(|(x, y, w)| [-2., 2.].into_iter().map(|h| {
            if crossed { CPoint::new(h * w, x * w, y * w, w) } else { CPoint::new(x * w, y * w, h * w, w) }
        }).collect()).collect();
        let u = vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.];
        Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 1, u, vec![0., 0., 1., 1.])?, false)))
    }
    let a = cylinder(false)?;
    let b = cylinder(true)?;
    for (name, first, second) in [
        ("spline-pair-wr75-steinmetz", &a, &b),
        ("spline-pair-wr75-steinmetz-swapped", &b, &a),
    ] {
        let da = first.natural_uv_domain_with_nurb(k)?;
        let db = second.natural_uv_domain_with_nurb(k)?;
        let hit = first.global_surface_intersect(k, &da, second, &db, [true, true],
            Some(solidcore::geom::tol::approx_tol3d(k, 1e-6)), None)?;
        let contacts = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        println!("{name}\t{}\t{contacts}", hit.curves_3d.len() - contacts);
        write_spatial_sections(k, name, &hit)?;
    }
    Ok(())
}

// Replays the external and internal lines in issue_395_tangential_contact_corpus.rs.
fn corpus_parallel_cylinder(z: f64, radius: f64, start: f64, length: f64) -> Result<Surface, Box<dyn Error>> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let circle = [
        (1., 0., 1.), (1., 1., w), (0., 1., 1.), (-1., 1., w), (-1., 0., 1.),
        (-1., -1., w), (0., -1., 1.), (1., -1., w), (1., 0., 1.),
    ];
    let rows = circle.into_iter().map(|(x, y, w)| [start, start + length].into_iter().map(|h| {
        CPoint::new(radius * x * w, h * w, (z + radius * y) * w, w)
    }).collect()).collect();
    let u = vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.];
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 1, u, vec![0., 0., 1., 1.])?, false)))
}

fn issue395_parallel_cylinders(k: &Kernel) -> Result<(), Box<dyn Error>> {
    use self::corpus_parallel_cylinder as cylinder;
    for (name, a, b) in [
        ("parallel-external", cylinder(1., 1., -1., 2.)?, cylinder(-1., 1., -2., 4.)?),
        ("parallel-internal", cylinder(-1., 1., -1., 2.)?, cylinder(0., 2., -2., 4.)?),
        ("parallel-band", cylinder(0., 1., -1., 2.)?, cylinder(0., 1., 0.2, 4.)?),
        ("parallel-band-touch", cylinder(0., 1., -1., 2.)?, cylinder(0., 1., 1., 4.)?),
    ] {
        for swapped in [false, true] {
            let (first, second) = if swapped { (&b, &a) } else { (&a, &b) };
            let da = first.natural_uv_domain_with_nurb(k)?;
            let db = second.natural_uv_domain_with_nurb(k)?;
            let hit = first.global_surface_intersect(k, &da, second, &db, [true, true],
                Some(solidcore::geom::tol::approx_tol3d(k, 1e-6)), None)?;
            let suffix = if swapped { "-swapped" } else { "" };
            let key = format!("spline-pair-{name}{suffix}");
            let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
            let coincident = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Coincident).count();
            println!("{key}\t{}\t{tangencies}\t{coincident}", hit.curves_3d.len());
            write_spatial_sections(k, &key, &hit)?;
        }
    }
    Ok(())
}

fn corpus_revolution(profile: &[(f64, f64, f64)], knots: Vec<f64>, degree: usize, along_x: bool,
    center_z: f64) -> Result<Surface, Box<dyn Error>> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let circle = [
        (1., 0., 1.), (1., 1., w), (0., 1., 1.), (-1., 1., w), (-1., 0., 1.),
        (-1., -1., w), (0., -1., 1.), (1., -1., w), (1., 0., 1.),
    ];
    let rows = circle.into_iter().map(|(x, y, wc)| profile.iter().map(|&(radius, height, wm)| {
        let w = wc * wm;
        if along_x {
            CPoint::new(height * w, radius * x * w, (center_z + radius * y) * w, w)
        } else {
            CPoint::new(radius * x * w, radius * y * w, (center_z + height) * w, w)
        }
    }).collect()).collect();
    let u = vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.];
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, degree, u, knots)?, false)))
}

fn corpus_sphere(center_z: f64) -> Result<Surface, Box<dyn Error>> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    corpus_revolution(&[(0., -1., 1.), (1., -1., w), (1., 0., 1.), (1., 1., w), (0., 1., 1.)],
        vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.], 2, true, center_z)
}

// Replays sphere_in_cylinder_circle from the same tangent-contact corpus.
fn issue395_sphere_in_cylinder(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let a = corpus_sphere(0.)?;
    let b = corpus_revolution(&[(1., -2., 1.), (1., 2., 1.)], vec![0., 0., 1., 1.], 1, true, 0.)?;
    for (name, first, second) in [
        ("spline-pair-sphere-in-cylinder", &a, &b),
        ("spline-pair-sphere-in-cylinder-swapped", &b, &a),
    ] {
        let da = first.natural_uv_domain_with_nurb(k)?;
        let db = second.natural_uv_domain_with_nurb(k)?;
        let hit = first.global_surface_intersect(k, &da, second, &db, [true, true],
            Some(solidcore::geom::tol::approx_tol3d(k, 1e-6)), None)?;
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        println!("{name}\t{}\t{tangencies}", hit.curves_3d.len());
        write_spatial_sections(k, name, &hit)?;
    }
    Ok(())
}

// Both supports are splines in the corpus case torus_plane_circle.
fn issue395_torus_plane(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let profile = [
        (2.5, 0.5, 1.), (2.5, 1., w), (2., 1., 1.), (1.5, 1., w), (1.5, 0.5, 1.),
        (1.5, 0., w), (2., 0., 1.), (2.5, 0., w), (2.5, 0.5, 1.),
    ];
    let torus = corpus_revolution(&profile, vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.], 2, false, 0.)?;
    let plane = corpus_plane(3.)?;
    for (name, first, second) in [
        ("spline-pair-torus-plane-circle", &torus, &plane),
        ("spline-pair-torus-plane-circle-swapped", &plane, &torus),
    ] {
        let da = first.natural_uv_domain_with_nurb(k)?;
        let db = second.natural_uv_domain_with_nurb(k)?;
        let hit = first.global_surface_intersect(k, &da, second, &db, [true, true],
            Some(solidcore::geom::tol::approx_tol3d(k, 1e-6)), None)?;
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        println!("{name}\t{}\t{tangencies}", hit.curves_3d.len());
        write_spatial_sections(k, name, &hit)?;
    }
    Ok(())
}

fn corpus_plane(size: f64) -> Result<Surface, Box<dyn Error>> {
    let rows = [-size, size].into_iter()
        .map(|x| [-size, size].into_iter().map(|y| CPoint::new(x, y, 0., 1.)).collect()).collect();
    let knots = vec![0., 0., 1., 1.];
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 1, 1, knots.clone(), knots)?, false)))
}

// Replays the remaining point, line, loop, and saddle cases in issue_395_tangential_contact_corpus.rs.
fn issue395_local_contacts(k: &Kernel) -> Result<(), Box<dyn Error>> {
    fn graph(ax: f64, ay: f64) -> Result<Surface, Box<dyn Error>> {
        let squared = [1., -1., 1.];
        let rows = (0..3).map(|i| (0..3).map(|j| {
            CPoint::new(i as f64 - 1., j as f64 - 1., ax * squared[i] + ay * squared[j], 1.)
        }).collect()).collect();
        let knots = vec![0., 0., 0., 1., 1., 1.];
        Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, 2, 2, knots.clone(), knots)?, false)))
    }
    fn ridge(degree: usize) -> Result<Surface, Box<dyn Error>> {
        let rows = (0..=degree).map(|i| [-1., 1.].into_iter().map(|y| {
            let z = if (degree - i) % 2 == 0 { 1. } else { -1. };
            CPoint::new(2. * i as f64 / degree as f64 - 1., y, z, 1.)
        }).collect()).collect();
        let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
        Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows, degree, 1, knots, vec![0., 0., 1., 1.])?, false)))
    }
    let plane = corpus_plane(2.)?;
    let wide_plane = corpus_plane(3.)?;
    let cylinder = corpus_parallel_cylinder(1., 1., -1., 2.)?;
    let quadratic = ridge(2)?;
    let cubic = ridge(3)?;
    let quartic = ridge(4)?;
    let quartic_circle = quartic_circle_patch()?;
    let sphere = corpus_sphere(1.)?;
    let paraboloid = graph(1., 1.)?;
    let saddle = graph(1., -1.)?;
    let parabolic_x = graph(1., 0.)?;
    let parabolic_y = graph(0., 1.)?;
    for (name, a, b) in [
        ("cylinder-plane-line", &cylinder, &plane),
        ("parabolic-cylinder-plane-line", &quadratic, &plane),
        ("cubic-plane-line", &cubic, &plane),
        ("quartic-ridge-plane-line", &quartic, &plane),
        ("quartic-plane-circle", &quartic_circle, &wide_plane),
        ("sphere-plane-point", &sphere, &plane),
        ("paraboloid-plane-point", &paraboloid, &plane),
        ("saddle-plane-node", &saddle, &plane),
        ("parabolic-cylinders-crossing-node", &parabolic_x, &parabolic_y),
    ] {
        for swapped in [false, true] {
            let (first, second) = if swapped { (b, a) } else { (a, b) };
            let da = first.natural_uv_domain_with_nurb(k)?;
            let db = second.natural_uv_domain_with_nurb(k)?;
            let hit = first.global_surface_intersect(k, &da, second, &db, [true, true],
                Some(solidcore::geom::tol::approx_tol3d(k, 1e-6)), None)?;
            let suffix = if swapped { "-swapped" } else { "" };
            let key = format!("spline-pair-{name}{suffix}");
            let contacts = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
            let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
            println!("{key}\t{}\t{contacts}\t{tangencies}", hit.curves_3d.len() - contacts);
            write_spatial_sections(k, &key, &hit)?;
        }
    }
    Ok(())
}

fn cylinder_plane(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let axis = Axis2Placement::new(Vec3::ZERO, x, y);
    let cylinder = Surface::from(Cone::create_canonical(k, &axis, 3., 3., 12., false, false)?);
    let a = cylinder.natural_uv_domain_with_nurb(k)?;
    for (name, center, u, v, clip) in [
        ("transverse", Vec3::new(0., 0., 5.), x, y, true),
        ("oblique", Vec3::new(0., 0., 5.), Vec3::new(1., 0., 0.5), y, false),
        ("height-clip", Vec3::new(0., 0., 0.5), Vec3::new(1., 0., 0.5), y, false),
        ("parallel", Vec3::new(1., 0., 0.), y, z, true),
        ("tangent", Vec3::new(3., 0., 0.), y, z, false),
        ("disjoint", Vec3::new(4., 0., 0.), y, z, true),
    ] {
        let plane = Surface::from(Plane::create_canonical(&Axis2Placement::new(center, u, v))?);
        let b = plane.natural_uv_domain_with_nurb(k)?;
        let mut hit = cylinder.global_surface_intersect(k, &a, &plane, &b, [true, true], Some(1e-6), None)?;
        // The pinned exact clip rejects the oblique UV proofs and overlapping tangent drops.
        // Observe the analytic spatial output for those cases.
        if clip {
            hit.clip_exact_curves(k, &cylinder, &a, &plane, &b, 1e-6)?;
        }
        let name = format!("cylinder-plane-{name}");
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        println!("{name}\t{}\t{tangencies}", hit.curves_3d.len());
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn cone_plane(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let axis = Axis2Placement::new(Vec3::ZERO, x, y);
    let conic = Surface::from(Cone::create_canonical(k, &axis, 2., 5., 12., false, false)?);
    let a = conic.natural_uv_domain_with_nurb(k)?;
    let SurfaceKind::Cone(cone) = conic.kind() else { return Err("Expected a cone".into()) };
    for (name, center, u, v) in [
        ("transverse", Vec3::new(0., 0., 5.), x, y),
        ("oblique", Vec3::new(0., 0., 5.), Vec3::new(1., 0., 0.5), y),
        ("oblique-clip", Vec3::new(0., 0., 0.5), Vec3::new(1., 0., 0.5), y),
        ("axial", Vec3::ZERO, y, z),
        ("tangent", Vec3::new(2., 0., 0.), Vec3::new(0.25, 0., 1.), y),
        ("parabolic", Vec3::new(1., 0., 0.), Vec3::new(0.25, 0., 1.), y),
        ("hyperbolic", Vec3::new(1., 0., 0.), y, z),
        ("disjoint", Vec3::new(0., 0., 14.), x, y),
    ] {
        let patch = Surface::from(Plane::create_canonical(&Axis2Placement::new(center, u, v))?);
        let b = patch.natural_uv_domain_with_nurb(k)?;
        let SurfaceKind::Plane(plane) = patch.kind() else { return Err("Expected a plane".into()) };
        let (needs_general, analytic) = cone.intersect_with_plane(k, &a, plane, &b, Some(1e-6))?;
        let hit = if needs_general {
            conic.global_surface_intersect(k, &a, &patch, &b, [true, true], Some(1e-5), None)?
        } else {
            analytic
        };
        let name = format!("cone-plane-{name}");
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        println!("{name}\t{}\t{tangencies}\t{}", hit.curves_3d.len(), u32::from(needs_general));
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn torus_plane(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let basis = Axis2Placement::new(Vec3::ZERO, x, y);
    for (name, major, minor, origin, u, v, window, clip) in [
        ("horizontal", 5., 2., Vec3::new(0., 0., 1.), x, y, None, true),
        ("equator", 5., 2., Vec3::ZERO, x, y, None, false),
        ("top", 5., 2., Vec3::new(0., 0., 2.), x, y, None, true),
        ("axis", 5., 2., Vec3::ZERO, y, z, None, true),
        ("window", 5., 2., Vec3::new(0., 0., 1.), x, y, Some(Extent2d::from_bounds(0., 0., 10., 10.)), true),
        ("away", 5., 2., Vec3::new(0., 0., 3.), x, y, None, true),
        ("horn", 2., 2., Vec3::ZERO, x, y, None, false),
        ("spindle", 1., 2., Vec3::ZERO, x, y, None, false),
        ("oblique", 5., 2., Vec3::ZERO, Vec3::new(1., 0., 0.125), y, None, false),
        ("offset-axial", 5., 2., Vec3::new(1., 0., 0.), y, z, None, false),
        ("steep", 5., 2., Vec3::new(0., 0., 1.), Vec3::new(1., 0., 1.5), y, None, false),
        ("oblique-window", 5., 2., Vec3::ZERO, Vec3::new(1., 0., 0.125), y,
            Some(Extent2d::from_bounds(-3., -2., 7., 8.)), false),
        ("villarceau", 5., 2., Vec3::ZERO, Vec3::new(1., 0., 2. / 21.0_f64.sqrt()), y, None, false),
        ("polar-window", 1., 2., Vec3::new(0., 0., 1.6), Vec3::new(1., 0., 0.1), y, None, false),
    ] {
        let torus = Surface::from(Torus::create_canonical(k, &basis, major, minor, TorusOptions::default(), None)?);
        let plane = Surface::from(Plane::create_canonical(&Axis2Placement::new(origin, u, v))?);
        let a = torus.natural_uv_domain_with_nurb(k)?;
        let b = window.unwrap_or(plane.natural_uv_domain_with_nurb(k)?);
        let SurfaceKind::Torus(t) = torus.kind() else { return Err("Expected a torus".into()) };
        let SurfaceKind::Plane(p) = plane.kind() else { return Err("Expected a plane".into()) };
        let (needs_general, analytic) = t.intersect_with_plane(k, p, &b, Some(1e-6))?;
        let mut hit = if needs_general {
            torus.global_surface_intersect(k, &a, &plane, &b, [true, true], Some(1e-5), None)?
        } else {
            analytic
        };
        if clip {
            hit.clip_exact_curves(k, &torus, &a, &plane, &b, 1e-6)?;
        }
        let name = format!("torus-plane-{name}");
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let contacts = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        println!("{name}\t{}\t{tangencies}\t{contacts}\t{}", hit.curves_3d.len() - contacts, u32::from(needs_general));
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn spline_plane(k: &Kernel, x: Vec3, y: Vec3) -> Result<(), Box<dyn Error>> {
    for (name, kind, height, window) in [
        ("saddle", 0, 0.0625, None),
        ("interior-loop", 1, 0.09, None),
        ("clipped-loop", 1, 0.09, Some(Extent2d::from_bounds(0.0, -1.0, 0.5, 2.0))),
        ("tangent", 1, 0., None),
        ("rational", 2, 0.12, None),
        ("overlap", 3, 0., None),
    ] {
        let degree = if kind == 0 || kind == 3 { 1 } else { 2 };
        let quadratic = [0.25, -0.25, 0.25];
        let rows = (0..=degree).map(|i| (0..=degree).map(|j| {
            let u = i as f64 / degree as f64;
            let v = j as f64 / degree as f64;
            let z = match kind { 0 => (u - 0.5) * (v - 0.5), 3 => 0., _ => quadratic[i] + quadratic[j] };
            if kind == 2 {
                let w = if i == 1 && j == 1 { 0.75 } else if i == j { 1.15 } else { 1. };
                CPoint::new(u * w, v * w, z * w, w)
            } else {
                CPoint::new(u, v, z, NOW)
            }
        }).collect()).collect();
        let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
        let patch = BSplineSurface::from_nurb(NurbSurface::new(rows, degree, degree, knots.clone(), knots)?, false);
        let surface = Surface::from(patch);
        let plane = Surface::from(Plane::create_canonical(&Axis2Placement::new(Vec3::new(0., 0., height), x, y))?);
        let a = surface.natural_uv_domain_with_nurb(k)?;
        let b = window.unwrap_or(plane.natural_uv_domain_with_nurb(k)?);
        let hit = surface.global_surface_intersect(k, &a, &plane, &b, [true, true], Some(1e-6), None)?;
        let contacts = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let name = format!("spline-plane-{name}");
        println!("{name}\t{}\t{contacts}", hit.curves_3d.len() - contacts);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn plane_plane(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let first = Surface::from(Plane::create_canonical(&Axis2Placement::new(Vec3::ZERO, x, y))?);
    let default_a = Extent2d::from_bounds(-2., -2., 2., 2.);
    let default_b = Extent2d::from_bounds(-0.75, -0.5, 1.25, 0.5);
    let unit = Extent2d::from_bounds(0., 0., 1., 1.);
    for (name, center, u, v, a, b) in [
        ("orthogonal", Vec3::new(1., 0., 0.), y, z, default_a, default_b),
        ("oblique", Vec3::new(0.25, 0., 0.25), Vec3::new(1., 1., 0.), Vec3::new(-0.25, 0.25, 1.),
            default_a, Extent2d::from_bounds(-1.5, -1., 1.5, 1.)),
        ("outside-window", Vec3::new(1., 4., 0.), y, z, default_a, default_b),
        ("endpoint", Vec3::new(0.5, 0., 0.), y, z, Extent2d::from_bounds(-1., 0., 1., 1.),
            Extent2d::from_bounds(1., -1., 2., 1.)),
        ("parallel", Vec3::new(0., 0., 0.01), x, y, default_a, default_a),
        ("coincident-overlap", Vec3::new(0.75, 0.5, 0.), x, Vec3::new(0., -1., 0.),
            unit, Extent2d::from_bounds(-0.5, -1., 1., 0.)),
        ("coincident-disjoint", Vec3::new(10., 0., 0.), x, y, default_a, default_a),
        ("coincident-edge", Vec3::new(1., 0., 0.), x, y, unit, unit),
        ("coincident-corner", Vec3::new(1., 1., 0.), x, y, unit, unit),
    ] {
        let second = Surface::from(Plane::create_canonical(&Axis2Placement::new(center, u, v))?);
        let mut hit = first.global_surface_intersect(k, &a, &second, &b, [true, true], Some(1e-6), None)?;
        if name == "endpoint" {
            // The interval overlap collapses to the midpoint of the native leader.
            // Its exact clip keeps only positive-length pieces.
            let curve = hit.curves_3d.first().ok_or("Missing native endpoint leader")?;
            let point = curve.evaluate_point(k, curve.natural_interval().evaluate(0.5))?;
            println!("plane-plane-endpoint-witness\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
        if !name.starts_with("coincident") {
            hit.clip_exact_curves(k, &first, &a, &second, &b, 1e-6)?;
        }
        let contacts = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let name = format!("plane-plane-{name}");
        println!("{name}\t{}\t{contacts}", hit.curves_3d.len() - contacts);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn radial_pairs(k: &Kernel, x: Vec3, y: Vec3) -> Result<(), Box<dyn Error>> {
    let first = Cone::create_canonical(k, &Axis2Placement::new(Vec3::ZERO, x, y), 5., 5., 12., false, false)?;
    let full = (0., 360., 0., 12.);
    let domain = |cone: &Cone, (u0, u1, v0, v1)| -> Result<Extent2d, Box<dyn Error>> {
        Ok(Extent2d::from_points(cone.convert_uv_from_step_to_nurbs(k, Vec2::new(u0, v0))?,
            cone.convert_uv_from_step_to_nurbs(k, Vec2::new(u1, v1))?))
    };
    for (name, origin, reverse, r0, r1, first_trim, second_trim) in [
        ("crossing", Vec3::new(6., 0., 0.), false, 5., 5., (0., 360., 1., 4.), (0., 360., 2., 5.)),
        ("reversed", Vec3::new(6., 0., 12.), true, 5., 5., (0., 360., 1., 9.), (0., 360., 2., 9.)),
        ("tangent", Vec3::new(10., 0., 0.), false, 5., 5., (0., 360., 0., 4.), full),
        ("internal-tangent", Vec3::new(3., 0., 0.), false, 2., 2., full, (0., 360., 3., 8.)),
        ("contained", Vec3::new(1., 0., 0.), false, 2., 2., full, full),
        ("separate", Vec3::new(11., 0., 0.), false, 5., 5., full, full),
        ("end-contacts", Vec3::new(6., 0., 0.), false, 5., 5., (0., 360., 1., 4.), (0., 360., 4., 9.)),
        ("angular-window", Vec3::new(6., 0., 0.), false, 5., 5., (0., 90., 1., 9.), (90., 180., 3., 10.)),
        ("coaxial-overlap", Vec3::ZERO, false, 5., 5., (0., 360., 1., 8.), (0., 360., 3., 6.)),
        ("coaxial-frustum", Vec3::ZERO, false, 4., 7., full, full),
    ] {
        let placement = Axis2Placement::new(origin, x, if reverse { -y } else { y });
        let other = Cone::create_canonical(k, &placement, r0, r1, 12., false, false)?;
        let a = domain(&first, first_trim)?;
        let b = domain(&other, second_trim)?;
        let (more, analytic) = first.intersect_with_cone(k, &a, &other, &b, Some(1e-6))?;
        let hit = if more {
            let a_s = Surface::from(first.clone());
            let b_s = Surface::from(other);
            a_s.global_surface_intersect(k, &a, &b_s, &b, [true, true], Some(1e-5), None)?
        } else {
            analytic
        };
        let contacts = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("radial-pairs-{name}");
        println!("{name}\t{}\t{contacts}\t{tangencies}\t{}", hit.curves_3d.len() - contacts, u32::from(more));
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn crossing_cylinders(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let make = |axis: Vec3, radial: Vec3, seam: f64| {
        let transverse = axis.cross(radial);
        let radial_at_seam = radial * seam.cos() + transverse * seam.sin();
        let placement = Axis2Placement::new(axis * -6., radial_at_seam, axis.cross(radial_at_seam));
        Cone::create_canonical(k, &placement, 2., 2., 12., false, false)
    };
    let domain = |cone: &Cone, (u0, u1, v0, v1)| -> Result<Extent2d, Box<dyn Error>> {
        Ok(Extent2d::from_points(cone.convert_uv_from_step_to_nurbs(k, Vec2::new(u0, v0))?,
            cone.convert_uv_from_step_to_nurbs(k, Vec2::new(u1, v1))?))
    };
    let full = (0., 360., 0., 12.);
    let oblique = x * 0.8 + z * 0.6;
    for (name, axis, seam, a, b) in [
        ("orthogonal", x, 0., full, full),
        ("oblique", oblique, 0.37, full, full),
        ("reversed", -oblique, 0.63, full, full),
        ("height-window", x, 0.21, (0., 360., 4.5, 6.8), (0., 360., 5.5, 7.1)),
        ("angular-window", x, 0.31, (0., 100., 0., 12.), (20., 235., 0., 12.)),
        ("separated-windows", x, 0., (0., 360., 9., 11.), full),
    ] {
        let first = make(z, x, 0.)?;
        let second = make(axis, y, seam)?;
        let (more, hit) = first.intersect_with_cone(k, &domain(&first, a)?, &second, &domain(&second, b)?, Some(1e-6))?;
        let name = format!("crossing-cylinders-{name}");
        println!("{name}\t{}\t{}", hit.curves_3d.len(), u32::from(more));
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn general_cylinders(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let make = |axis: Vec3, radial: Vec3, radius: f64, offset: Vec3| {
        let placement = Axis2Placement::new(offset + axis * -6., radial, axis.cross(radial));
        Cone::create_canonical(k, &placement, radius, radius, 12., false, false)
    };
    let domain = |cone: &Cone, (u0, u1, v0, v1)| -> Result<Extent2d, Box<dyn Error>> {
        Ok(Extent2d::from_points(cone.convert_uv_from_step_to_nurbs(k, Vec2::new(u0, v0))?,
            cone.convert_uv_from_step_to_nurbs(k, Vec2::new(u1, v1))?))
    };
    let full = (0., 360., 0., 12.);
    let oblique = x * 0.8 + z * 0.6;
    for (name, axis, displacement, radius, a, b) in [
        ("unequal-orthogonal", x, Vec3::ZERO, 3., full, full),
        ("unequal-oblique", oblique, Vec3::ZERO, 1.5, full, full),
        ("skew-equal", x, y * 0.7, 2., full, full),
        ("skew-unequal", oblique, y * 2.5, 1.5, full, full),
        ("skew-separate", x, y * 4.5, 2., full, full),
        ("skew-contact", x, y * 4., 2., full, full),
        ("unequal-window", x, Vec3::ZERO, 3., (28., 230., 6., 10.), (0., 270., 5., 7.)),
    ] {
        let first = make(z, x, 2., Vec3::ZERO)?;
        let second = make(axis, y, radius, displacement)?;
        let da = domain(&first, a)?;
        let db = domain(&second, b)?;
        let (more, analytic) = first.intersect_with_cone(k, &da, &second, &db, Some(1e-6))?;
        let hit = if more {
            Surface::from(first).global_surface_intersect(k, &da, &Surface::from(second), &db,
                [true, true], Some(1e-5), None)?
        } else {
            analytic
        };
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let name = format!("general-cylinders-{name}");
        println!("{name}\t{}\t{points}\t{}", hit.curves_3d.len() - points, u32::from(more));
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn off_axis_sphere_radial(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let angular = Axis2Placement::new(Vec3::ZERO, x, y);
    for (name, offset, center_height, radius, bottom, top, clip, tilt) in [
        ("two-loops", 1., 6., 4., 2., 2., false, false),
        ("one-loop", 3., 6., 2., 2., 2., false, false),
        ("external-contact", 4., 6., 2., 2., 2., false, false),
        ("external-gap", 4.4, 6., 2., 2., 2., false, false),
        ("inside-gap", 0.4, 6., 1.2, 2., 2., false, false),
        ("clipped-window", 2.2, 6., 2.8, 2., 2., true, true),
        ("growing-cone", 3., 6., 2.5, 1., 3., false, false),
        ("narrowing-cone", 1.5, 6., 3., 3., 1., false, true),
        ("common-apex", 3., 0., 3., 0., 3., false, false),
    ] {
        let center = offset * x + center_height * z;
        let frame = Axis2Placement::new(center, if tilt { z } else { x }, y);
        let sphere = Sphere::create_canonical(k, &frame, radius)?;
        let cone = Cone::create_canonical(k, &angular, bottom, top, 12., false, false)?;
        let sky = Surface::from(sphere.clone());
        let radial = Surface::from(cone.clone());
        let d1 = sky.natural_uv_domain_with_nurb(k)?;
        let d2 = if clip {
            Extent2d::from_points(cone.convert_uv_from_step_to_nurbs(k, Vec2::new(20., 5.5))?,
                cone.convert_uv_from_step_to_nurbs(k, Vec2::new(155., 9.5))?)
        } else {
            radial.natural_uv_domain_with_nurb(k)?
        };
        let (more, analytic) = sphere.intersect_with_cone(k, &d1, &cone, &d2, Some(1e-6))?;
        let hit = if more {
            sky.global_surface_intersect(k, &d1, &radial, &d2, [true, true], Some(1e-5), None)?
        } else {
            analytic
        };
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let name = format!("off-axis-{name}");
        println!("{name}\t{}\t{points}\t{}", hit.curves_3d.len() - points, u32::from(more));
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn noncoaxial_cone_pairs(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let slanted = x * 0.8 + z * 0.6;
    let sixty = x * (3_f64.sqrt()/2.) + z * 0.5;
    let make = |axis: Vec3, radial: Vec3, origin: Vec3, bottom: f64, top: f64| {
        let frame = Axis2Placement::new(origin, radial, axis.cross(radial));
        Cone::create_canonical(k, &frame, bottom, top, 12., false, false)
    };
    let full = (0., 360., 0., 12.);
    let domain = |s: &Cone, (u0, u1, v0, v1)| -> Result<Extent2d, Box<dyn Error>> {
        Ok(Extent2d::from_points(s.convert_uv_from_step_to_nurbs(k, Vec2::new(u0,v0))?,
            s.convert_uv_from_step_to_nurbs(k, Vec2::new(u1,v1))?))
    };
    for (name, axis, origin, a0, a1, b0, b1, da, db) in [
        ("parallel-cylinder-cone", z, x * 1.6, 1., 4., 2., 2., full, full),
        ("parallel-opposed-cones", z, x * 0.7, 1., 4., 4., 1., full, full),
        ("parallel-trim-window", z, x * 1.6, 1., 4., 2., 2., (0., 95., 2., 9.), (35., 165., 4., 10.)),
        ("parallel-contained", z, x * 0.4, 1., 2., 4., 5., full, full),
        ("skew-cylinder-cone", slanted, y - slanted * 6. + z * 6., 2., 2., 1., 3., full, full),
        ("skew-two-cones", slanted, y * 0.8 - slanted * 6. + z * 6., 1., 3., 3., 1., full, full),
        ("apex-generators", sixty, Vec3::ZERO, 0., 12., 0., 12., full, full),
        ("apex-only", x, Vec3::ZERO, 0., 3.6, 0., 4.2, full, full),
    ] {
        let a = make(z, x, Vec3::ZERO, a0, a1)?;
        let b = make(axis, y, origin, b0, b1)?;
        let d1 = domain(&a, da)?;
        let d2 = domain(&b, db)?;
        let (more, exact) = a.intersect_with_cone(k, &d1, &b, &d2, Some(1e-6))?;
        let hit = if more {
            Surface::from(a).global_surface_intersect(k, &d1, &Surface::from(b), &d2, [true, true], Some(1e-5), None)?
        } else {
            exact
        };
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let name = format!("cone-pair-{name}");
        println!("{name}\t{}\t{points}\t{}", hit.curves_3d.len() - points, u32::from(more));
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn sphere_torus(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let placement = Axis2Placement::new(Vec3::ZERO, x, y);
    for (name, major, minor, center, radius, tilt, trim) in [
        ("central-two-rings", 4., 1., Vec3::ZERO, 4., false, false),
        ("axial-two-rings", 4., 1., z * 1.5, 4.3, true, false),
        ("coaxial-gap", 4., 1., Vec3::ZERO, 2.2, false, false),
        ("outer-tangent-ring", 4., 1., Vec3::ZERO, 5., false, false),
        ("offset-tube-loop", 4., 1., x * 4., 1.5, false, false),
        ("offset-larger-loop", 4., 1., x * 5.8 + z * 0.3, 2.2, true, false),
        ("offset-trimmed-window", 4., 1., x * 4., 1.5, true, true),
        ("spindle-inner-rings", 1., 2., Vec3::ZERO, 1.5, false, false),
    ] {
        let torus = Torus::create_canonical(k, &placement, major, minor, TorusOptions::default(), None)?;
        let sphere = Sphere::create_canonical(k, &Axis2Placement::new(center, if tilt { z } else { x }, y), radius)?;
        let a = Surface::from(sphere);
        let b = Surface::from(torus.clone());
        let da = a.natural_uv_domain_with_nurb(k)?;
        let db = if trim {
            Extent2d::from_points(torus.convert_uv_from_step_to_nurbs(k, Vec2::new(0., 20.))?,
                torus.convert_uv_from_step_to_nurbs(k, Vec2::new(55., 240.))?)
        } else {
            b.natural_uv_domain_with_nurb(k)?
        };
        let hit = a.global_surface_intersect(k, &da, &b, &db, [true, true], Some(1e-5), None)?;
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangent = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("sphere-torus-{name}");
        println!("{name}\t{}\t{points}\t{tangent}", hit.curves_3d.len() - points);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn torus_radial(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let tilt = x * 0.8 + z * 0.6;
    let torus_frame = Axis2Placement::new(Vec3::ZERO, x, y);
    for (name, major, minor, axis, origin, r0, r1, trim) in [
        ("coaxial-cylinder", 5., 2., z, z * -6., 5., 5., false),
        ("coaxial-tangent", 5., 2., z, z * -6., 7., 7., false),
        ("coaxial-gap", 5., 2., z, z * -6., 8., 8., false),
        ("coaxial-cone", 5., 2., z, z * -6., 4., 6., false),
        ("parallel-offset-cylinder", 5., 2., z, x * 5. - z * 6., 1.4, 1.4, false),
        ("parallel-trimmed-cylinder", 5., 2., z, x * 5. - z * 6., 1.4, 1.4, true),
        ("skew-cylinder", 5., 2., x, x * -6. + z * 0.4, 2.8, 2.8, false),
        ("skew-cone", 5., 2., tilt, tilt * -6. + y, 1.5, 3.5, false),
        ("spindle-coaxial-cylinder", 1., 2., z, z * -6., 0.5, 0.5, false),
    ] {
        let torus = Torus::create_canonical(k, &torus_frame, major, minor, TorusOptions::default(), None)?;
        let cone = Cone::create_canonical(k, &Axis2Placement::new(origin, y, axis.cross(y)), r0, r1, 12., false, false)?;
        let a = Surface::from(torus.clone());
        let b = Surface::from(cone.clone());
        let da = if trim {
            Extent2d::from_points(torus.convert_uv_from_step_to_nurbs(k, Vec2::new(0., 20.))?,
                torus.convert_uv_from_step_to_nurbs(k, Vec2::new(60., 260.))?)
        } else {
            a.natural_uv_domain_with_nurb(k)?
        };
        let db = if trim {
            Extent2d::from_points(cone.convert_uv_from_step_to_nurbs(k, Vec2::new(0., 3.))?,
                cone.convert_uv_from_step_to_nurbs(k, Vec2::new(105., 10.))?)
        } else {
            b.natural_uv_domain_with_nurb(k)?
        };
        let hit = a.global_surface_intersect(k, &da, &b, &db, [true, true], Some(1e-5), None)?;
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("torus-radial-{name}");
        println!("{name}\t{}\t{points}\t{tangencies}", hit.curves_3d.len() - points);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn coaxial_tori(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let torus = Torus::create_canonical(k, &Axis2Placement::new(Vec3::ZERO, x, y), 5., 2., TorusOptions::default(), None)?;
    let a = Surface::from(torus.clone());
    for (name, major, minor, height, trim) in [
        ("transverse", 5., 2., 1.5, false),
        ("external-tangent", 5., 2., 4., false),
        ("gap", 5., 2., 5., false),
        ("unequal", 4., 1.5, 0.5, false),
        ("contained", 5., 1., 0.5, false),
        ("clipped", 5., 2., 1.5, true),
        ("ring-spindle-gap", 1., 2., 0.5, false),
    ] {
        let other = Torus::create_canonical(k, &Axis2Placement::new(z * height, y, z.cross(y)), major, minor, TorusOptions::default(), None)?;
        let b = Surface::from(other.clone());
        let da = if trim {
            Extent2d::from_points(torus.convert_uv_from_step_to_nurbs(k, Vec2::new(20., 0.))?,
                torus.convert_uv_from_step_to_nurbs(k, Vec2::new(190., 350.))?)
        } else {
            a.natural_uv_domain_with_nurb(k)?
        };
        let db = if trim {
            Extent2d::from_points(other.convert_uv_from_step_to_nurbs(k, Vec2::new(30., 10.))?,
                other.convert_uv_from_step_to_nurbs(k, Vec2::new(165., 340.))?)
        } else {
            b.natural_uv_domain_with_nurb(k)?
        };
        let hit = a.global_surface_intersect(k, &da, &b, &db, [true, true], Some(1e-5), None)?;
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("coaxial-tori-{name}");
        println!("{name}\t{}\t{points}\t{tangencies}", hit.curves_3d.len() - points);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn parallel_tori(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let a = Surface::from(Torus::create_canonical(k, &Axis2Placement::new(Vec3::ZERO, x, y),
        5., 2., TorusOptions::default(), None)?);
    let da = a.natural_uv_domain_with_nurb(k)?;
    for (name, height) in [("offset", 0.), ("offset-height", 1.5)] {
        let b = Surface::from(Torus::create_canonical(k, &Axis2Placement::new(x * 2. + z * height, y, z.cross(y)),
            5., 2., TorusOptions::default(), None)?);
        let db = b.natural_uv_domain_with_nurb(k)?;
        let hit = a.global_surface_intersect(k, &da, &b, &db, [true, true], Some(1e-5), None)?;
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("parallel-tori-{name}");
        println!("{name}\t{}\t{points}\t{tangencies}", hit.curves_3d.len() - points);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn centered_tori(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let first = Torus::create_canonical(k, &Axis2Placement::new(Vec3::ZERO, x, y), 5., 2., TorusOptions::default(), None)?;
    let a = Surface::from(first.clone());
    let tilt = x * 0.8 + z * 0.6;
    for (name, axis, clip) in [("orthogonal", x, false), ("tilted", tilt, false), ("clipped", tilt, true)] {
        let second = Torus::create_canonical(k, &Axis2Placement::new(Vec3::ZERO, y, axis.cross(y)), 5., 2.,
            TorusOptions::default(), None)?;
        let b = Surface::from(second.clone());
        let da = if clip {
            Extent2d::from_points(first.convert_uv_from_step_to_nurbs(k, Vec2::new(20., 0.))?,
                first.convert_uv_from_step_to_nurbs(k, Vec2::new(190., 350.))?)
        } else {
            a.natural_uv_domain_with_nurb(k)?
        };
        let db = if clip {
            Extent2d::from_points(second.convert_uv_from_step_to_nurbs(k, Vec2::new(30., 10.))?,
                second.convert_uv_from_step_to_nurbs(k, Vec2::new(165., 340.))?)
        } else {
            b.natural_uv_domain_with_nurb(k)?
        };
        let hit = a.global_surface_intersect(k, &da, &b, &db, [true, true], Some(1e-5), None)?;
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("centered-tori-{name}");
        println!("{name}\t{}\t{points}\t{tangencies}", hit.curves_3d.len() - points);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn spatial_tori(k: &Kernel, x: Vec3, y: Vec3, z: Vec3) -> Result<(), Box<dyn Error>> {
    let first = Torus::create_canonical(k, &Axis2Placement::new(Vec3::ZERO, x, y), 5., 2., TorusOptions::default(), None)?;
    let a = Surface::from(first.clone());
    let tilt = x * 0.8 + z * 0.6;
    for (name, origin, clip) in [
        ("centered-unequal", Vec3::ZERO, false),
        ("skew", x + y * 0.7, false),
        ("gap", x + y * 19., false),
        ("skew-clipped", x + y * 0.7, true),
        ("centered-unequal-clipped", Vec3::ZERO, true),
    ] {
        let second = Torus::create_canonical(k, &Axis2Placement::new(origin, y, tilt.cross(y)),
            4., 1.5, TorusOptions::default(), None)?;
        let b = Surface::from(second.clone());
        let da = if clip {
            Extent2d::from_points(first.convert_uv_from_step_to_nurbs(k, Vec2::new(20., 0.))?,
                first.convert_uv_from_step_to_nurbs(k, Vec2::new(190., 350.))?)
        } else {
            a.natural_uv_domain_with_nurb(k)?
        };
        let db = if clip {
            Extent2d::from_points(second.convert_uv_from_step_to_nurbs(k, Vec2::new(30., 10.))?,
                second.convert_uv_from_step_to_nurbs(k, Vec2::new(165., 340.))?)
        } else {
            b.natural_uv_domain_with_nurb(k)?
        };
        let hit = a.global_surface_intersect(k, &da, &b, &db, [true, true], Some(1e-5), None)?;
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("spatial-tori-{name}");
        println!("{name}\t{}\t{points}\t{tangencies}", hit.curves_3d.len() - points);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn spline_pairs(k: &Kernel) -> Result<(), Box<dyn Error>> {
    let full = Extent2d::from_points(Vec2::new(0.,0.), Vec2::new(1.,1.));
    let window_a = Extent2d::from_points(Vec2::new(0.2,0.1), Vec2::new(0.83,0.74));
    let window_b = Extent2d::from_points(Vec2::new(0.32,0.2), Vec2::new(0.95,0.65));
    for (name, kind, clip, reverse) in [
        ("crossing", 1, false, false),
        ("clipped-crossing", 1, true, true),
        ("closed-loop", 2, false, false),
        ("clipped-loop", 2, true, false),
        ("isolated-tangent", 3, false, false),
        ("tangent-line", 4, false, false),
        ("saddle-vertex", 5, false, false),
        ("separated", 6, false, false),
        ("reversed-overlap", 0, true, true),
        ("rational-crossed-cylinders", 7, false, false),
        ("projective-tangent-point", 3, false, false),
        ("projective-tangent-line", 4, false, false),
        ("projective-overlap", 0, true, true),
        ("projective-saddle", 5, false, false),
        ("warped-tangent-point", 3, false, false),
        ("warped-tangent-line", 4, false, false),
        ("warped-clipped-overlap", 0, true, true),
        ("warped-saddle", 5, false, false),
        ("product-tangent-point", 3, false, false),
        ("product-tangent-line", 4, false, false),
    ] {
        let (a,b) = if kind == 7 { (spline_pair_cylinder(false)?, spline_pair_cylinder(true)?) }
            else if name.starts_with("warped") { (spline_pair_graph(0,false,false)?, spline_pair_warped_graph(kind,reverse)?) }
            else if name.starts_with("product") { (spline_pair_graph(0,false,false)?, spline_pair_rational_graph(kind)?) }
            else { (spline_pair_graph(0,false,false)?, spline_pair_graph(kind,reverse,name.starts_with("projective"))?) };
        let (da, db) = if clip { (window_a, window_b) } else { (full, full) };
        let hit = match a.global_surface_intersect(k, &da, &b, &db, [true,true], Some(1e-5), None) {
            Ok(hit) => hit,
            Err(error) => { println!("{name}\terr\t{error}"); continue; }
        };
        let points = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Touching).count();
        let tangencies = hit.curve_types.iter().filter(|&&kind| kind == TsectCurveType::Tangent).count();
        let name = format!("spline-pair-{name}");
        println!("{name}\t{}\t{points}\t{tangencies}", hit.curves_3d.len() - points);
        write_spatial_sections(k, &name, &hit)?;
    }
    Ok(())
}

fn spline_pair_graph(kind: u8, reverse: bool, warp: bool) -> Result<Surface, Box<dyn Error>> {
    let squared = [1., -1., 1.];
    let rows = (0..=2).map(|i| (0..=2).map(|j| {
        let x = if reverse { 1. - i as f64 } else { i as f64 - 1. };
        let y = j as f64 - 1.;
        let a = squared[i] + squared[j];
        let q = match kind {
            1 => x - 0.3 * y,
            2 => a - 0.5,
            3 => a,
            4 => squared[i],
            5 => x * y,
            6 => a + 0.3,
            _ => 0.,
        };
        let z = 0.17*a + 0.11*x*y + q;
        let w = 0.85_f64.powi(i as i32) * 1.12_f64.powi(j as i32);
        if warp { CPoint::new(x*w,y*w,z*w,w) } else { CPoint::new(x,y,z,NOW) }
    }).collect()).collect();
    let knots = vec![0.,0.,0.,1.,1.,1.];
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows,2,2,knots.clone(),knots)?,false)))
}

fn spline_pair_warped_graph(kind: u8, reverse: bool) -> Result<Surface, Box<dyn Error>> {
    let (x, xx) = elevated_quadratic(-1., 0.22, 1.);
    let (y, yy) = elevated_quadratic(-1., -0.19, 1.);
    let rows = (0..=4).map(|i| (0..=4).map(|j| {
        let ix = if reverse { 4 - i } else { i };
        let (u, v) = (x[ix], y[j]);
        let radius_squared = xx[ix] + yy[j];
        let offset = match kind {
            3 => radius_squared,
            4 => xx[ix],
            5 => u * v,
            _ => 0.,
        };
        let w = 0.94_f64.powi(i as i32) * 1.07_f64.powi(j as i32);
        CPoint::new(u * w, v * w, (0.17 * radius_squared + 0.11 * u * v + offset) * w, w)
    }).collect()).collect();
    let knots = [vec![0.; 5], vec![1.; 5]].concat();
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows,4,4,knots.clone(),knots)?,false)))
}

fn elevated_quadratic(a: f64, b: f64, c: f64) -> ([f64; 5], [f64; 5]) {
    ([a, (a + b) / 2., (a + 4. * b + c) / 6., (b + c) / 2., c],
     [a * a, a * b, (a * c + 2. * b * b) / 3., b * c, c * c])
}

fn spline_pair_rational_graph(kind: u8) -> Result<Surface, Box<dyn Error>> {
    fn multiply(a: [f64; 3], b: [f64; 3]) -> [f64; 5] {
        [a[0] * b[0], (a[0] * b[1] + a[1] * b[0]) / 2.,
         (a[0] * b[2] + 4. * a[1] * b[1] + a[2] * b[0]) / 6.,
         (a[1] * b[2] + a[2] * b[1]) / 2., a[2] * b[2]]
    }
    let wu = [1., 1.22, 0.92];
    let wv = [0.96, 1.14, 1.];
    let xu = [-wu[0], 0.22 * wu[1], wu[2]];
    let yv = [-wv[0], -0.19 * wv[1], wv[2]];
    let u2 = multiply(wu, wu);
    let v2 = multiply(wv, wv);
    let x = multiply(xu, wu);
    let y = multiply(yv, wv);
    let xx = multiply(xu, xu);
    let yy = multiply(yv, yv);
    let rows = (0..=4).map(|i| (0..=4).map(|j| {
        let squared_u = xx[i] * v2[j];
        let squared_v = u2[i] * yy[j];
        let offset = if kind == 3 { squared_u + squared_v } else { squared_u };
        let z = 0.17 * (squared_u + squared_v) + 0.11 * x[i] * y[j] + offset;
        CPoint::new(x[i] * v2[j], u2[i] * y[j], z, u2[i] * v2[j])
    }).collect()).collect();
    let knots = [vec![0.; 5], vec![1.; 5]].concat();
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows,4,4,knots.clone(),knots)?,false)))
}

fn spline_pair_cylinder(crossed: bool) -> Result<Surface, Box<dyn Error>> {
    let arc = [(1.,0.,1.),(1.,1.,std::f64::consts::FRAC_1_SQRT_2),(0.,1.,1.)];
    let rows = arc.into_iter().map(|(x,y,w)| [-1.,1.].into_iter().map(|h| {
        if crossed { CPoint::new(h*w,0.8*x*w,0.8*y*w,w) } else { CPoint::new(x*w,y*w,h*w,w) }
    }).collect()).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(NurbSurface::new(rows,2,1,vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.])?,false)))
}

fn write_spatial_sections(k: &Kernel, name: &str, hit: &SurfaceIntersection) -> Result<(), Box<dyn Error>> {
    for (i, piece) in hit.curves_3d.iter().enumerate() {
        let interval = piece.natural_interval();
        let kind = match hit.curve_types[i] {
            TsectCurveType::Tangent => 1,
            TsectCurveType::Touching => 2,
            _ => 0,
        };
        print!("{name}-{i}\t{kind}");
        for fraction in [0., 0.125, 0.25, 0.5, 0.75, 0.875, 1.] {
            let point = piece.evaluate_point(k, interval.evaluate(fraction))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
        println!();
    }
    Ok(())
}

fn write_pieces(k: &Kernel, name: &str, hit: &SurfaceIntersection) -> Result<(), Box<dyn Error>> {
    println!("{name}\t{}", hit.curves_3d.len());
    for (i, piece) in hit.curves_3d.iter().enumerate() {
        let t = piece.natural_interval();
        print!("{name}-{i}\t{:.17e}", hit.deviations[i]);
        for f in [0., 0.125, 0.25, 0.5, 0.75, 0.875, 1.] {
            let a = piece.evaluate_point(k, t.evaluate(f))?;
            let b = hit.surface1_uv_curves[i].as_ref().ok_or("Missing first UV")?.evaluate_point(k, t.evaluate(f))?;
            let c = hit.surface2_uv_curves[i].as_ref().ok_or("Missing second UV")?.evaluate_point(k, t.evaluate(f))?;
            print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", a.x, a.y, a.z, b.x, b.y, c.x, c.y);
        }
        println!();
    }
    Ok(())
}

fn write_loop(k: &Kernel, name: &str, hit: &SurfaceIntersection) -> Result<(), Box<dyn Error>> {
    let touches = hit.curve_types == [TsectCurveType::Touching];
    let mut radius = 0.0_f64;
    for curve in &hit.curves_3d {
        let domain = curve.natural_interval();
        for i in 0..=16 {
            let point = curve.evaluate_point(k, domain.evaluate(f64::from(i) / 16.))?;
            radius = radius.max(point.x.hypot(point.y));
        }
    }
    println!("{name}\t{}\t{radius:.17e}", u32::from(touches));
    Ok(())
}
