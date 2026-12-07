// Measures the native circular fillet preview after the executive selects both supports from a B-rep edge.
use solidcore::{
    Brep, Kernel,
    blend::fillet_executive::session::FilletSession,
    boolean::api_brep::boolean_union,
    curve::curve::Curve,
    math::{Point3, Vec3},
    primitive::{api_curves::create_ellipse, api_primitives::{create_box, create_cylinder}},
    sweep::api_brep::create_linear_sweep,
    surface::surface::Surface,
    topology::{EdgeId, edge, vertex},
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| measure().map_err(|error| error.to_string()))?
        .join().map_err(|_| "rolling-ball preview worker panicked")??;
    Ok(())
}

pub fn run_bounded() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| measure_bounded().map_err(|error| error.to_string()))?
        .join().map_err(|_| "bounded round worker panicked")??;
    Ok(())
}

fn measure_bounded() -> Result<(), Box<dyn Error>> {
    use solidcore::{
        Point2, blend::fillet_section::{series::Trunc, station::{StationOptions, gn_solve_station_with}},
        geom::extent2d::{Extent2d, SS_NONE},
        nurbs::{b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as NlSurface},
        nurbs::b_spline_surface_n_lib::EvaluateFlags,
        surface::{cone::Cone, offset_surface::OffsetSurface, sphere::{Sphere, SphereOptions}, torus::{Torus, TorusOptions}},
    };
    let mut k = Kernel::default();
    k.fixes.offset_extension_from_base = true;
    k.fixes.offset_extension_as_itself = true;
    // This deliberately reaches beyond the opposite radial face. The finite sector's
    // fillet executive can fail at rail trimming. Compare the contact solver itself.
    let rows = [-2., 14.].into_iter().map(|x| vec![CPoint::new(x, 0., -8., NOW), CPoint::new(x, 0., 10., NOW)]).collect();
    let cap = Surface::from(BSplineSurface::from_nurb(NlSurface::new(rows, 1, 1,
        vec![-2., -2., 14., 14.], vec![-8., -8., 10., 10.])?, false));
    for (key, top_radius) in [("cylinder-sector", 5.), ("cone-sector", 4.)] {
        let mut cone = Cone::new_bounded(Point3::ZERO, Vec3::X, Vec3::Y, 5., top_radius, 0., 8., 8., false, false, false);
        cone.make_nurb(&k)?;
        let support = Surface::from(cone);
        let original = support.natural_uv_domain_with_nurb(&k)?;
        let mut offset = OffsetSurface::new(&k, -0.7, support, true, SS_NONE)?;
        offset.set_allow_extension(true);
        let u = original.u_max() + original.size().x * 0.6;
        offset.evaluate_point_extending(&k, Point2::new(u, original.mid().y))?;
        let wall = offset.extended_base_surface().ok_or("missing analytic sector extension")?;
        let guide = BSplineCurve::create_line_segment(3, Point3::new(5., 0., 0.), Point3::new(top_radius, 0., 8.))?;
        print!("{key}");
        for fraction in [0.2, 0.4, 0.7] {
            let v = original.evaluate(0., fraction).y;
            let (station, _) = gn_solve_station_with(&k, [wall, &cap], &guide, fraction,
                [u, v, 5. + fraction * (top_radius - 5.) - 0.7, 8. * fraction],
                [0.7, 0.7], [-1., -1.], Trunc::new(0, 1)?, 1e-10,
                StationOptions { top: 1, ..StationOptions::default() }).0?;
            let x = 5. + fraction * (top_radius - 5.);
            let z = 8. * fraction;
            print!("\t{x:.17e}\t0\t{z:.17e}");
            for data in [&station.v, &station.f[0], &station.f[1]] {
                for coordinate in &data.a {
                    print!("\t{:.17e}", coordinate.at(0, 0));
                }
            }
            if station.x[0].at(0, 0) <= original.u_max() {
                return Err(format!("{key}: the contact did not leave its angular chart").into());
            }
        }
        println!();
    }
    let sphere = Sphere::new(&k, Point3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., -60., 3., 60.), 5.,
        SphereOptions { swap_uv: false, inside_out: false, circle_nurb: None })?;
    let torus = Torus::new(&k, Point3::ZERO, Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., 0., 3., 360.), 8., 3.,
        TorusOptions { swap_uv: false, inside_out: false, circle_nurb: None })?;
    for (key, source, major) in [("sphere-sector", Surface::from(sphere), 0.), ("torus-sector", Surface::from(torus), 8.)] {
        let original = source.natural_uv_domain_with_nurb(&k)?;
        let mut offset = OffsetSurface::new(&k, -0.7, source.clone_for_evaluation()?, true, SS_NONE)?;
        offset.set_allow_extension(true);
        let u = original.u_max() + original.size().x * 0.6;
        offset.evaluate_point_extending(&k, Point2::new(u, original.mid().y))?;
        let wall = offset.extended_base_surface().ok_or("missing curved sector extension")?;
        print!("{key}");
        for fraction in [0.12, 0.38, 0.74] {
            let uv = original.evaluate(0., fraction);
            let jets = source.evaluate(&k, uv, 1, 1, EvaluateFlags::default())?;
            let p = jets[0][0];
            let tangent = jets[0][1].unitize()?;
            let outward = p - Point3::new(major, 0., 0.);
            let sign = if jets[1][0].cross(jets[0][1]).dot(outward) > 0. { -1. } else { 1. };
            let guide = BSplineCurve::create_line_segment(3, p - tangent, p + tangent)?;
            let (station, _) = gn_solve_station_with(&k, [wall, &cap], &guide, 0.5,
                [u, uv.y, p.x, p.z], [0.7, 0.7], [sign, -1.],
                Trunc::new(0, 1)?, 1e-10, StationOptions { top: 1, ..StationOptions::default() }).0?;
            if station.x[0].at(0, 0) <= original.u_max() {
                return Err(format!("{key}: the contact did not leave its angular chart").into());
            }
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
            for data in [&station.v, &station.f[0], &station.f[1]] {
                for coordinate in &data.a {
                    print!("\t{:.17e}", coordinate.at(0, 0));
                }
            }
        }
        println!();
    }
    Ok(())
}

fn measure() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let plate = create_box(&mut k, Point3::new(-6., -6., 0.), 12., 12., 4.)?;
    let boss = create_cylinder(&mut k, Vec3::new(0., 0., 4.), 3., 4.)?;
    let shoulder = boolean_union(&mut k, plate, boss)?;
    let mut bodies = [
        ("box", create_box(&mut k, Point3::ZERO, 7., 5., 4.)?, false),
        ("convex-rim", create_cylinder(&mut k, Vec3::ZERO, 3., 4.)?, true),
        ("concave-rim", shoulder, true),
    ];
    for (key, body, radial) in &mut bodies {
        let id = find_edge(body, *radial)?;
        let mut session = FilletSession::new(&mut k, body)?;
        session.prepare_constant_radius_edges(&mut k, &[id], 0.5, 1, 1, 1.)?;
        let previews = session.preview_fillet_surfaces(&mut k)?;
        let mut sections = None;
        for surface in previews.iter().flatten() {
            for across_u in [false, true] {
                if let Some(cuts) = read_sections(&k, surface, *radial, across_u)? {
                    if sections.replace(cuts).is_some() {
                        return Err(format!("{key}: ambiguous circular preview").into());
                    }
                }
            }
        }
        let sections = sections.ok_or_else(|| format!("{key}: missing circular preview"))?;
        print!("{key}");
        for (cut, _) in sections {
            for value in cut {
                print!("\t{value:.17e}");
            }
        }
        println!();
        print_midpoints(key, sections.map(|(_, point)| {
            let source = if *radial { let length = point.x.hypot(point.y); Point3::new(3. * point.x / length, 3. * point.y / length, 4.) }
                else { Point3::new(point.x, 0., 4.) };
            (source, point)
        }));
    }
    let ellipse = Curve::from(create_ellipse(&k, Point3::ZERO, 3., 2.)?);
    let mut body = create_linear_sweep(&mut k, &[Some(&ellipse)], Vec3::Z, 4., true)?;
    let id = find_edge(&body, true)?;
    let mut session = FilletSession::new(&mut k, &mut body)?;
    session.prepare_constant_radius_edges(&mut k, &[id], 0.5, 1, 1, 1.)?;
    let previews = session.preview_fillet_surfaces(&mut k)?;
    let mut sections = None;
    for surface in previews.iter().flatten() {
        for across_u in [false, true] {
            if let Some(cuts) = read_elliptic_sections(&k, surface, across_u, [0.17, 0.39, 0.81])? {
                if sections.replace((surface, across_u, cuts)).is_some() {
                    return Err("ambiguous elliptic preview".into());
                }
            }
        }
    }
    let (surface, across_u, sections) = sections.ok_or("missing elliptic preview")?;
    print!("elliptic-rim");
    for (center, wall, cap, _) in sections {
        for point in [center, wall, cap] {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z);
        }
    }
    println!();
    print_midpoints("elliptic-rim", sections.map(|(_, wall, _, point)| (Point3::new(wall.x, wall.y, 4.), point)));
    let closed = read_elliptic_sections(&k, surface, across_u, [0.001, 0.249, 0.251, 0.499, 0.501, 0.749, 0.751, 0.999])?
        .ok_or("missing sections around the elliptic joins")?;
    print_midpoints("elliptic-rim-closed", closed.map(|(_, wall, _, point)| (Point3::new(wall.x, wall.y, 4.), point)));
    Ok(())
}

fn print_midpoints<const N: usize>(key: &str, samples: [(Point3, Point3); N]) {
    print!("{key}-section-midpoints");
    for (source, midpoint) in samples {
        for p in [source, midpoint] {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
    }
    println!();
}

type ContactSection = (Point3, Point3, Point3, Point3);

fn read_elliptic_sections<const N: usize>(k: &Kernel, surface: &Surface, across_u: bool, stations: [f64; N])
    -> Result<Option<[ContactSection; N]>, Box<dyn Error>> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let mut sections = [(Point3::ZERO, Point3::ZERO, Point3::ZERO, Point3::ZERO); N];
    for (section, along) in sections.iter_mut().zip(stations) {
        let read = |across| {
            let uv = if across_u { domain.evaluate(across, along) } else { domain.evaluate(along, across) };
            surface.evaluate_point(k, uv)
        };
        let a = read(0.)?;
        let middle = read(0.5)?;
        let b = read(1.)?;
        let (wall, cap) = if a.z < b.z { (a, b) } else { (b, a) };
        if (wall.z - 3.5).abs() > 1e-6 || (cap.z - 4.).abs() > 1e-6 {
            return Ok(None);
        }
        let Some(center) = read_circle_center(wall, middle, cap, 0.5) else { return Ok(None) };
        *section = (center, wall, cap, middle);
    }
    Ok(Some(sections))
}

fn read_circle_center(start: Point3, middle: Point3, end: Point3, radius: f64) -> Option<Point3> {
    let d = middle - start;
    let e = end - start;
    let cross = d.cross(e);
    let denom = 2. * cross.dot(cross);
    if denom < 1e-12 {
        return None;
    }
    let offset = (e.cross(cross) * d.dot(d) + cross.cross(d) * e.dot(e)) * (1. / denom);
    ((offset.dot(offset).sqrt() - radius).abs() <= 1e-6).then_some(start + offset)
}

fn find_edge(body: &Brep, radial: bool) -> Result<EdgeId, Box<dyn Error>> {
    let mut found = None;
    for id in body.edges().ids() {
        if edge::is_closed(body, id)? != radial {
            continue;
        }
        let (Some(start), Some(end)) = (edge::start_vertex(body, id)?, edge::end_vertex(body, id)?) else { continue };
        let matches = |p: Point3| {
            (p.z - 4.).abs() < 1e-8 && if radial { (p.x.hypot(p.y) - 3.).abs() < 1e-8 } else { p.y.abs() < 1e-8 }
        };
        if matches(vertex::point(body, start)?) && matches(vertex::point(body, end)?) {
            if found.replace(id).is_some() {
                return Err("ambiguous edge".into());
            }
        }
    }
    found.ok_or("missing edge".into())
}

fn read_sections(k: &Kernel, surface: &Surface, radial: bool, across_u: bool) -> Result<Option<[([f64; 6], Point3); 3]>, Box<dyn Error>> {
    let domain = surface.natural_uv_domain_with_nurb(k)?;
    let mut cuts = [([0.; 6], Point3::ZERO); 3];
    for (cut, along) in cuts.iter_mut().zip([0.34, 0.49, 0.64]) {
        let read = |across| {
            let uv = if across_u { domain.evaluate(across, along) } else { domain.evaluate(along, across) };
            surface.evaluate_point(k, uv)
        };
        let p = read(0.)?;
        let q = read(0.5)?;
        let r = read(1.)?;
        let in_plane = |other: Point3| {
            if radial {
                (p.x * other.y - p.y * other.x).abs() < 1e-6 && p.x * other.x + p.y * other.y > 0.
            } else {
                (p.x - other.x).abs() < 1e-6
            }
        };
        if !in_plane(q) || !in_plane(r) {
            return Ok(None);
        }
        let across = |v: Point3| if radial { v.x.hypot(v.y) } else { v.y };
        let (px, qx, rx) = (across(p), across(q), across(r));
        let (dx, dy, ex, ey) = (qx - px, q.z - p.z, rx - px, r.z - p.z);
        let denom = 2. * (dx * ey - dy * ex);
        if denom.abs() < 1e-10 {
            return Ok(None);
        }
        let (d2, e2) = (dx * dx + dy * dy, ex * ex + ey * ey);
        let (cx, cy) = ((d2 * ey - dy * e2) / denom, (dx * e2 - d2 * ex) / denom);
        if (cx.hypot(cy) - 0.5).abs() > 1e-6 {
            return Ok(None);
        }
        let (lower, upper) = if p.z < r.z { ([px, p.z], [rx, r.z]) } else { ([rx, r.z], [px, p.z]) };
        *cut = ([px + cx, p.z + cy, lower[0], lower[1], upper[0], upper[1]], q);
    }
    Ok(Some(cuts))
}
