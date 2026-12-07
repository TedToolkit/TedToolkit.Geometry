use std::error::Error;

use solidcore::{
    Brep, Kernel,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
    geom::extent1d::Extent1d,
    math::{Point2, Point3, Vec3},
    nurbs::{b_spline_curve::p1::BSplineCurve, b_spline_surface::BSplineSurface, crv_basic::Curve as Net, math::{CPoint, NOW}, srf_basic},
    primitive::{api_curves::{create_circle, create_line_segment}, api_primitives::create_cylinder_surface,
        api_trim_ops::{create_planar_faces, project_and_trim, trim_project_parallel, trim_surface_with_3d_curves, TrimObject}},
    surface::surface::Surface,
    topology::{brep::{p1::find_side_of_curve, p10::TrimType}, edge, edgeuse::p1 as edgeuse, face::p2 as face, loopuse},
};

use super::conical_apex_and_torus_offset::emit;
use super::native_exact_canal::observe_inserted;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let line = Curve::from(BSplineCurve::create_line_segment(3, Vec3::new(-1., 0., 0.), Vec3::X)?);
    let square = |points: [(f64, f64); 5]| {
        let controls = points.into_iter().map(|(x, y)| CPoint::new(x, y, 0., NOW)).collect();
        let knots = vec![0., 0., 1., 2., 3., 4., 4.];
        Net::new(controls, 1, knots).map(|net| Curve::from(BSplineCurve::from_nurb(net, 3, false)))
    };
    let first = square([(0., 0.), (1., 0.), (1., 1.), (0., 1.), (0., 0.)])?;
    let second = square([(1., 0.), (1., 1.), (0., 1.), (0., 0.), (1., 0.)])?;
    let vertical = Curve::from(BSplineCurve::create_line_segment(3, Vec3::ZERO, Vec3::Z)?);
    for (name, curve, p, axis) in [
        ("left", &line, Point3::new(0.25, 0.5, 3.), Vec3::Z),
        ("right", &line, Point3::new(0.25, -0.5, 3.), Vec3::Z),
        ("reverse-axis", &line, Point3::new(0.25, -0.5, 3.), -Vec3::Z),
        ("end", &line, Point3::new(1., -0.5, 3.), Vec3::Z),
        ("beyond", &line, Point3::new(2., -0.5, 3.), Vec3::Z),
        ("before", &line, Point3::new(-3., 1., 3.), Vec3::Z),
        ("on", &line, Point3::new(0.25, 1e-7, 3.), Vec3::Z),
        ("collapsed", &vertical, Point3::new(0.25, 1., 3.), Vec3::Z),
        ("closed-corner", &first, Point3::new(-1., -1., 3.), Vec3::Z),
        ("closed-shift", &second, Point3::new(-1., -1., 3.), Vec3::Z),
        ("closed-edge", &first, Point3::new(0.5, -1., 3.), Vec3::Z),
    ] {
        let side = find_side_of_curve(&k, curve, p, axis, 1e-6);
        emit(&format!("side-{name}"), [side.map_or(0., |right| if right { 1. } else { -1. })]);
    }

    let p = [Point3::new(0., 0., 0.), Point3::new(10., 0., 0.),
        Point3::new(10., 10., 0.), Point3::new(0., 10., 0.)];
    let sides: Vec<Curve> = (0..4).map(|i| {
        create_line_segment(p[i], p[(i + 1) % 4]).map(Curve::from)
    }).collect::<Result<_, _>>()?;
    let open = Curve::from(BSplineCurve::create_line_segment(3, Vec3::new(-4., 4., 3.), Vec3::new(14., 4., 3.))?);
    let circle = Curve::from(create_circle(Point3::new(5., 5., 3.), 2.)?);
    for (name, cutter, reference, mode) in [
        ("keep-line", &open, Point3::new(5., 2., 2.), TrimType::KeepPoint),
        ("delete-line", &open, Point3::new(5., 2., 2.), TrimType::DeletePoint),
        ("split-line", &open, Point3::new(5., 4., 2.), TrimType::Split),
        ("keep-disc", &circle, Point3::new(5.5, 5., 2.), TrimType::KeepPoint),
        ("delete-disc", &circle, Point3::new(5.5, 5., 2.), TrimType::DeletePoint),
        ("split-disc", &circle, Point3::new(5.5, 5., 2.), TrimType::Split),
    ] {
        let mut sheet = create_planar_faces(&mut k, &sides)?;
        if name == "keep-line" {
            project_and_trim(&mut k, &mut sheet, cutter, Vec3::Z, reference)?;
        } else {
            sheet = trim_project_parallel(&mut k, TrimObject::Brep(Box::new(sheet)), cutter, Vec3::Z, reference, mode)?;
        }
        observe_inserted(name, sheet)?;
    }
    let extended = Curve::from(BSplineCurve::create_line_segment(3, Vec3::new(-4., 4., 3.), Vec3::new(26., 4., 3.))?);
    let mut two_faces = sides;
    for i in 0..4 {
        let offset = Vec3::new(12., 0., 0.);
        two_faces.push(Curve::from(create_line_segment(p[i] + offset, p[(i + 1) % 4] + offset)?));
    }
    for (name, mode) in [("keep-two-sheets", TrimType::KeepPoint), ("split-two-sheets", TrimType::Split)] {
        let sheet = create_planar_faces(&mut k, &two_faces)?;
        let result = trim_project_parallel(&mut k, TrimObject::Brep(Box::new(sheet)), &extended,
            Vec3::Z, Point3::new(5., 2., 2.), mode)?;
        observe_inserted(name, result)?;
    }
    Ok(())
}

pub(super) fn run_slits() -> Result<(), Box<dyn Error>> {
    let square = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)];
    let pentagon = [(0.6, 0.), (1., 0.), (1., 1.), (0., 1.), (0., 0.6)];
    let mut k = Kernel::default();
    for (name, vertices, y0, y1, reference, mode) in [
        ("anchored-left", square.as_slice(), -1., 0.5, (0.25, 0.25), TrimType::KeepPoint),
        ("anchored-right", square.as_slice(), -1., 0.5, (0.75, 0.25), TrimType::KeepPoint),
        ("anchored-reversed", square.as_slice(), 0.5, -1., (0.25, 0.25), TrimType::Split),
        ("anchored-remove", square.as_slice(), -1., 0.5, (0.25, 0.25), TrimType::DeletePoint),
        ("pentagon-left", pentagon.as_slice(), -1., 0.5, (0.25, 0.4), TrimType::KeepPoint),
        ("pentagon-right", pentagon.as_slice(), -1., 0.5, (0.75, 0.25), TrimType::KeepPoint),
        ("detached-split", square.as_slice(), 0.25, 0.75, (0.25, 0.5), TrimType::Split),
        ("detached-keep", square.as_slice(), 0.25, 0.75, (0.25, 0.5), TrimType::KeepPoint),
    ] {
        let mut sides = Vec::with_capacity(vertices.len());
        for (i, &(x, y)) in vertices.iter().enumerate() {
            let (next_x, next_y) = vertices[(i + 1) % vertices.len()];
            sides.push(Curve::from(create_line_segment(Point3::new(x, y, 0.), Point3::new(next_x, next_y, 0.))?));
        }
        let sheet = create_planar_faces(&mut k, &sides)?;
        let cutter = Curve::from(create_line_segment(Point3::new(0.5, y0, 1.), Point3::new(0.5, y1, 1.))?);
        let trimmed = trim_project_parallel(&mut k, TrimObject::Brep(Box::new(sheet)), &cutter, Vec3::Z,
            Point3::new(reference.0, reference.1, 0.), mode)?;
        observe_slits(&k, name, &trimmed)?;
        if trimmed.faces().ids().next().is_none() {
            emit(&format!("{name}-inserted"), [
                0., trimmed.edges().ids().count() as f64, trimmed.vertices().ids().count() as f64, 0., 0., 0., 0.,
            ]);
        } else {
            observe_inserted(name, trimmed)?;
        }
    }
    Ok(())
}

fn observe_slits(k: &Kernel, name: &str, b: &Brep) -> Result<(), Box<dyn Error>> {
    let mut counts = [0., 0., 0.];
    let mut ends = [0.; 4];
    for id in b.faces().ids() {
        let loops = face::loops(b, id, false, None)?;
        counts[0] += loops.len() as f64;
        for (index, l) in loops.into_iter().enumerate() {
            let mut seen = std::collections::BTreeSet::new();
            for eu in loopuse::loop_edgeuses(b, l)? {
                let Some(e) = edgeuse::edge(b, eu)? else { continue; };
                if seen.insert(e) {
                    continue;
                }
                counts[1] += 1.;
                counts[2] += f64::from(index != 0);
                let curve = edge::curve(b, e)?.ok_or("missing slit curve")?;
                let range = edge::interval(b, e)?;
                let a = curve.evaluate_point(k, range.min())?;
                let z = curve.evaluate_point(k, range.max())?;
                ends = [a.x, a.y.min(z.y), z.x, a.y.max(z.y)];
            }
        }
    }
    emit(&format!("{name}-slits"), counts.into_iter().chain(ends));
    Ok(())
}

pub(super) fn run_surface_trims() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let rows = vec![vec![CPoint::new(0., 0., 0., 1.), CPoint::new(0., 1., 0., 1.)],
        vec![CPoint::new(1., 0., 0., 1.), CPoint::new(1., 1., 2., 1.)]];
    let knots = vec![0., 0., 1., 1.];
    let net = srf_basic::Surface::new(rows, 1, 1, knots.clone(), knots)?;
    let support = Surface::from(BSplineSurface::from_nurb(net, false));
    let outer = [(0.1, 0.15), (0.9, 0.15), (0.9, 0.85), (0.1, 0.85)];
    let hole = [(0.35, 0.35), (0.35, 0.65), (0.65, 0.65), (0.65, 0.35)];
    for (name, with_hole, lift) in [("outer", false, 0.), ("holed", true, 0.), ("off-support", false, 0.2)] {
        let mut curves = Vec::new();
        for boundary in [&outer, &hole].into_iter().take(if with_hole { 2 } else { 1 }) {
            for (i, &(u, v)) in boundary.iter().enumerate() {
                let (s, t) = boundary[(i + 1) % boundary.len()];
                curves.push(Curve::from(create_line_segment(Point3::new(u, v, 2. * u * v + lift),
                    Point3::new(s, t, 2. * s * t + lift))?));
            }
        }
        let counts = if with_hole { vec![4, 4] } else { vec![4] };
        let trimmed = trim_surface_with_3d_curves(&mut k, support.clone(), &counts, curves);
        if name == "off-support" {
            match trimmed {
                Err(_) => emit(name, [1., 0., 0.]),
                Ok(body) => {
                    let mut gap: f64 = 0.;
                    let mut missing = 0.;
                    for id in body.faces().ids() {
                        let surface = face::surface(&body, id)?.ok_or("missing face support")?;
                        for l in face::loops(&body, id, false, None)? {
                            for eu in loopuse::loop_edgeuses(&body, l)? {
                                let Some(e) = edgeuse::edge(&body, eu)? else { continue; };
                                let Some(uv) = edgeuse::uv_trim_curve(&body, eu)?.0 else { missing += 1.; continue; };
                                let q = uv.evaluate_point(&k, uv.natural_interval().evaluate(0.5))?;
                                let p = surface.evaluate_point(&k, Point2::new(q.x, q.y))?;
                                let c = edge::curve(&body, e)?.ok_or("missing edge curve")?;
                                let spatial = c.evaluate_point(&k, edge::interval(&body, e)?.evaluate(0.5))?;
                                gap = gap.max((p - spatial).length());
                            }
                        }
                    }
                    emit(name, [0., gap, missing]);
                },
            }
        } else {
            observe_inserted(name, trimmed?)?;
        }
    }
    Ok(())
}

pub(super) fn run_creased_surface_trims() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for (name, along_u, with_hole, left_only) in [
        ("u-crossing", true, false, false),
        ("u-holed", true, true, false),
        ("u-hole-left", true, true, false),
        ("v-crossing", false, false, false),
        ("u-miss", true, false, true),
    ] {
        let value = |u: f64, v: f64| Point3::new(u, v, 2. * ((if along_u { u } else { v }) - 0.5).max(0.));
        let full = [0., 0.5, 1.];
        let ends = [0., 1.];
        let (u_sites, v_sites) = if along_u { (full.as_slice(), ends.as_slice()) } else { (ends.as_slice(), full.as_slice()) };
        let rows = u_sites.iter().map(|&u| v_sites.iter().map(|&v| {
            let p = value(u, v);
            CPoint::new(p.x, p.y, p.z, NOW)
        }).collect()).collect();
        let knots = |knotted| if knotted { vec![0., 0., 0.5, 1., 1.] } else { vec![0., 0., 1., 1.] };
        let net = srf_basic::Surface::new(rows, 1, 1, knots(along_u), knots(!along_u))?;
        let support = Surface::from(BSplineSurface::from_nurb(net, false));
        let upper = if left_only { 0.4 } else { 0.9 };
        let outer = [(0.1, 0.15), (upper, 0.15), (upper, 0.85), (0.1, 0.85)];
        let (hole_first, hole_last) = if name == "u-hole-left" { (0.2, 0.4) } else { (0.35, 0.65) };
        let hole = [(hole_first, 0.35), (hole_first, 0.65), (hole_last, 0.65), (hole_last, 0.35)];
        let mut curves = Vec::new();
        for boundary in [&outer, &hole].into_iter().take(if with_hole { 2 } else { 1 }) {
            for (index, &(u, v)) in boundary.iter().enumerate() {
                let (s, t) = boundary[(index + 1) % boundary.len()];
                let (a, b) = if along_u { (u, s) } else { (v, t) };
                if (a - 0.5) * (b - 0.5) < 0. {
                    let fraction = (0.5 - a) / (b - a);
                    let points = [value(u, v), value(u + (s - u) * fraction, v + (t - v) * fraction), value(s, t)];
                    let controls = points.into_iter().map(|p| CPoint::new(p.x, p.y, p.z, NOW)).collect();
                    let piece = Net::new(controls, 1, vec![0., 0., fraction, 1., 1.])?;
                    curves.push(Curve::from(BSplineCurve::from_nurb(piece, 3, false)));
                } else {
                    curves.push(Curve::from(create_line_segment(value(u, v), value(s, t))?));
                }
            }
        }
        let counts = if with_hole { &[4, 4][..] } else { &[4][..] };
        let mut result = trim_surface_with_3d_curves(&mut k, support, counts, curves)?;
        let mut shared = 0.;
        let mut open = 0.;
        let mut rim_count = 0.;
        let mut rim_length = 0.;
        for id in result.edges().ids() {
            let incident = edge::faces(&result, id, None)?;
            shared += f64::from(incident.len() == 2);
            open += f64::from(incident.len() == 1);
            let curve = edge::curve(&result, id)?.ok_or("missing trimmed edge curve")?;
            let interval = edge::interval(&result, id)?;
            let a = curve.evaluate_point(&k, interval.min())?;
            let b = curve.evaluate_point(&k, interval.max())?;
            let fixed = |p: Point3| if along_u { p.x } else { p.y };
            if (fixed(a) - 0.5).abs() < 1e-6 && (fixed(b) - 0.5).abs() < 1e-6 {
                rim_count += 1.;
                rim_length += (b - a).length();
            }
        }
        emit(&format!("{name}-crease"), [shared, rim_count, rim_length]);
        // The source bodies can have regenerated pcurves in a different interval from their edges.
        // Read topology and measure area in the kernel before record conversion.
        let faces = result.faces().ids().count() as f64;
        let edges = result.edges().ids().count() as f64;
        let vertices = result.vertices().ids().count() as f64;
        let area = solidcore::mass::integrator::properties::brep_area(&k, &mut result, 1e-9)?;
        emit(&format!("{name}-inserted"), [faces, edges, vertices, open, 0., 0., area]);
    }
    Ok(())
}

pub(super) fn run_projected_surface() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let rows = vec![vec![CPoint::new(0., 0., 0., NOW), CPoint::new(0., 1., 0., NOW)],
        vec![CPoint::new(1., 0., 0., NOW), CPoint::new(1., 1., 2., NOW)]];
    let knots = vec![0., 0., 1., 1.];
    let support = Surface::from(BSplineSurface::from_nurb(
        srf_basic::Surface::new(rows, 1, 1, knots.clone(), knots)?, false));
    let cutter = Curve::from(create_line_segment(Point3::new(-1., 0.4, 3.), Point3::new(2., 0.4, 3.))?);
    for (name, mode) in [("keep", TrimType::KeepPoint), ("remove", TrimType::DeletePoint), ("split", TrimType::Split)] {
        let mut body = trim_project_parallel(&mut k, TrimObject::Surface(Box::new(support.clone())), &cutter,
            Vec3::Z, Point3::new(0.5, 0.2, 1.), mode)?;
        let faces = body.faces().ids().count() as f64;
        let edges = body.edges().ids().count() as f64;
        let vertices = body.vertices().ids().count() as f64;
        let mut open = 0.;
        let mut cut = 0.;
        for id in body.edges().ids() {
            open += f64::from(edge::faces(&body, id, None)?.len() == 1);
            let curve = edge::curve(&body, id)?.ok_or("missing trim edge")?;
            let range = edge::interval(&body, id)?;
            let a = curve.evaluate_point(&k, range.min())?;
            let b = curve.evaluate_point(&k, range.max())?;
            if (a.y - 0.4).abs() < 1e-6 && (b.y - 0.4).abs() < 1e-6 {
                cut += (b - a).length();
            }
        }
        let area = solidcore::mass::integrator::properties::brep_area(&k, &mut body, 1e-9)?;
        emit(name, [faces, edges, vertices, open, cut, area]);
    }
    Ok(())
}

pub(super) fn run_periodic_surface_trims() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    let support = Surface::from(create_cylinder_surface(&k, Point3::ZERO, 2., 4.)?);
    for (name, start, end, hole) in [
        ("away", 60., 140., None),
        ("crossing", -45., 45., None),
        ("single-side-hole", -45., 45., Some((15., 30.))),
        ("crossed-hole", -45., 45., Some((-30., 15.))),
    ] {
        let mut curves = cylinder_ring(start, end, 1., 3., &k, false)?;
        if let Some((first, last)) = hole {
            curves.extend(cylinder_ring(first, last, 1.5, 2.5, &k, true)?);
        }
        let counts = if hole.is_some() { &[4, 4][..] } else { &[4][..] };
        let attempt = trim_surface_with_3d_curves(&mut k, support.clone(), counts, curves);
        let mut body = match attempt {
            Ok(body) => body,
            Err(error) if error.to_string().contains("crosses the surface's closure more than once") => {
                emit(name, [0.]);
                continue;
            }
            Err(error) => return Err(format!("{name}: {error:?}").into()),
        };
        let mut loops = Vec::new();
        for id in body.faces().ids() {
            loops.push(face::loops(&body, id, false, None)?.len() as f64);
        }
        loops.sort_by(f64::total_cmp);
        let mut shared = 0.;
        let mut length = 0.;
        for id in body.edges().ids() {
            if edge::faces(&body, id, None)?.len() != 2 {
                continue;
            }
            shared += 1.;
            let curve = edge::curve(&body, id)?.ok_or("missing seam curve")?;
            length += curve.length(&k, &edge::interval(&body, id)?, 1e-9)?;
        }
        let area = solidcore::mass::integrator::properties::brep_area(&k, &mut body, 1e-8)?;
        emit(name, [1., body.faces().ids().count() as f64, body.edges().ids().count() as f64,
            body.vertices().ids().count() as f64, shared, length, area].into_iter().chain(loops));
    }
    Ok(())
}

fn cylinder_ring(start: f64, end: f64, low: f64, high: f64, k: &Kernel, reverse: bool) -> Result<Vec<Curve>, Box<dyn Error>> {
    let point = |angle: f64, z| {
        let (sin, cos) = angle.to_radians().sin_cos();
        Point3::new(2. * cos, 2. * sin, z)
    };
    let arc = |z| Ellipse::new_circle(k, Point3::new(0., 0., z), Vec3::X, Vec3::Y,
        Extent1d::from_min_max(start, end), 2., &EllipseOptions::default());
    let lower = Curve::from(arc(low)?);
    let mut upper = Curve::from(arc(high)?);
    upper.reverse_parameterization(k, &upper.natural_interval())?;
    let mut ring = vec![lower, Curve::from(create_line_segment(point(end, low), point(end, high))?),
        upper, Curve::from(create_line_segment(point(start, high), point(start, low))?)];
    if reverse {
        ring.reverse();
        for curve in &mut ring {
            curve.reverse_parameterization(k, &curve.natural_interval())?;
        }
    }
    Ok(ring)
}
