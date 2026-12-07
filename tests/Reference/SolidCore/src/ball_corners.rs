// Uses the apex constructions in fork_smlib125_four_round_corners.rs, including a sharper triangular apex.
use solidcore::{
    Brep, Kernel,
    blend::{fillet_executive::session::FilletSession, fillet_solver::p1::FilletSurfaceGeneratorType},
    boolean::api_brep::{boolean_difference, boolean_intersection},
    curve::curve::Curve,
    eval::{Surface as EvalSurface, SurfaceEval},
    math::{Point3, Vec3},
    primitive::{api_curves::create_line_segment, api_primitives::{create_box, create_partial_cone,
        create_partial_cylinder, create_partial_sphere, create_pyramid, create_sphere}},
    query::api_queries::edge_closest_point,
    sweep::api_brep::create_linear_sweep,
    topology::EdgeId,
    topology::brep::{
        p5::{StitchAndOrientOptions, stitch_and_orient},
        validation::{CheckLevel, check_brep},
    },
};
use solidcore_convert::brep::to_record;
use solidcore_record::brep::Surface;
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let radius = 2.;
    let mut k = Kernel::default();
    let mut body = create_pyramid(&mut k, Point3::new(0., 0., 0.), 40., 30.)?;
    let edges = body.edge_list().to_vec();
    round(&mut k, &mut body, &edges, radius)?;
    let center = Point3::new(0., 0., 30. - radius * 1.5_f64.hypot(1.));
    write_case(&mut k, &mut body, "pyramid", center, radius, 2)?;

    let apex = Point3::new(10., 10., 25.);
    let radius = 1.75;
    let z = ((1. + 2. * 116.0_f64.to_radians().cos()) / 3.).sqrt();
    let r = (1. - z * z).sqrt();
    let normals = [0., 120., 240.].map(|a: f64| {
        let (sin, cos) = a.to_radians().sin_cos();
        Vec3::new(r * cos, r * sin, z)
    });
    let mut k = Kernel::default();
    for &name in solidcore::kernel::UpstreamFixes::NAMES {
        *k.fixes.flag_mut(name).ok_or("Unknown fix")? = true;
    }
    let (mut body, edges) = sharp_apex(&mut k, apex, &normals)?;
    round(&mut k, &mut body, &edges, radius)?;
    let center = Point3::new(apex.x, apex.y, apex.z - radius / z);
    write_case(&mut k, &mut body, "wide", center, radius, 3)?;

    for name in ["sphere", "cylinder", "cone"] {
        rounded_sector(&mut k, name)?;
    }
    rounded_ball_intersection(&mut k, true)?;
    rounded_ball_intersection(&mut k, false)?;
    Ok(())
}

fn write_case(k: &mut Kernel, body: &mut Brep, key: &str, center: Point3, radius: f64, expected: usize) -> Result<(), Box<dyn Error>> {
    let (record, _) = to_record(k, body)?;
    let mut count = 0;
    for face in &record.faces {
        let Surface::BallPatch { center: c, radius: r } = face.surface else { continue; };
        let actual_center = Point3::new(c[0], c[1], c[2]);
        if (r - radius).abs() >= 1e-10 || center.distance(actual_center) >= 1e-9 {
            continue;
        }
        let Surface::RationalSpline { u_knots, v_knots, homogeneous } = face.nurbs.as_ref().ok_or("Missing ball form")? else {
            return Err("Expected rational ball patch".into());
        };
        let eval = SurfaceEval::new(&EvalSurface::RationalSpline {
            u_knots: u_knots.clone(), v_knots: v_knots.clone(), homogeneous: homogeneous.clone(),
        })?;
        let (u0, u1) = (u_knots[0], *u_knots.last().ok_or("Missing U knots")?);
        let (v0, v1) = (v_knots[0], *v_knots.last().ok_or("Missing V knots")?);
        let point = |u, v| eval.point([u0 + u * (u1 - u0), v0 + v * (v1 - v0)]).ok_or("Missing ball point");
        let pole = point(0., 0.)?;
        let also_pole = point(1., 0.)?;
        if (pole.x - also_pole.x).hypot(pole.y - also_pole.y).hypot(pole.z - also_pole.z) > 1e-9 {
            return Err("Expected a collapsed starting V boundary".into());
        }
        print!("{key}-{count}\t{:.17e}\t{:.17e}\t{:.17e}\t{r:.17e}", actual_center.x, actual_center.y, actual_center.z);
        for p in [pole, point(0., 1.)?, point(1., 1.)?] {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
        for (u, v) in [(0., 0.4), (0.19, 0.52), (0.5, 0.5), (0.76, 0.27), (1., 0.6)] {
            let (p, du, dv) = eval.derivs(u0 + u * (u1 - u0), v0 + v * (v1 - v0)).ok_or("Missing ball jet")?;
            let (du, dv) = (du * (u1 - u0), dv * (v1 - v0));
            print!("\t{u:.17e}\t{v:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
            for d in [du, dv] {
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", d.x, d.y, d.z);
            }
        }
        println!();
        count += 1;
    }
    if count != expected {
        return Err(format!("Expected {expected} ball patches in {key}, found {count}").into());
    }
    Ok(())
}

fn rounded_sector(k: &mut Kernel, name: &str) -> Result<(), Box<dyn Error>> {
    let (mut body, center, picks) = if name == "sphere" {
        let body = create_partial_sphere(k, Point3::ZERO, 10., 0., 90.)?;
        let m = 10. / 2.0_f64.sqrt();
        (body, Point3::new(1., 1., 79.0_f64.sqrt()), [
            Point3::new(0., 0., 5.), Point3::new(m, 0., m), Point3::new(0., m, m),
        ])
    } else {
        let (body, top, slope) = if name == "cylinder" {
            (create_partial_cylinder(k, Point3::ZERO, 10., 20., 0., 90.)?, 10., 0.)
        } else {
            (create_partial_cone(k, Point3::ZERO, 10., 7., 20., 0., 90.)?, 7., -0.15_f64)
        };
        let section = 10. + 19. * slope - slope.hypot(1.);
        let m = top / 2.0_f64.sqrt();
        (body, Point3::new((section * section - 1.).sqrt(), 1., 19.), [
            Point3::new((top + 10.) / 2., 0., 10.), Point3::new(top / 2., 0., 20.), Point3::new(m, m, 20.),
        ])
    };
    let edges = picks.iter().map(|&point| pick(k, &body, point)).collect::<Result<Vec<_>, _>>()?;
    round(k, &mut body, &edges, 1.).map_err(|error| format!("Rounding {name}: {error}"))?;
    write_case(k, &mut body, name, center, 1., 1)
}

fn rounded_ball_intersection(k: &mut Kernel, planar: bool) -> Result<(), Box<dyn Error>> {
    let first = create_sphere(k, Point3::ZERO, 10.)?;
    let second = create_sphere(k, Point3::new(5., 0., 0.), 10.)?;
    let lens = boolean_intersection(k, first, second)?;
    let y = (100.0_f64 - 2.5 * 2.5 - 6. * 6.).sqrt();
    let (name, tool, center, picks) = if planar {
        ("one-plane", create_box(k, Point3::new(-20., -20., 0.), 40., 40., 20.)?,
            Point3::new(2.5, (81.0_f64 - 6.25 - 1.).sqrt(), 1.),
            [Point3::new(8., 6., 0.), Point3::new(-3., 6., 0.), Point3::new(2.5, y, 6.)])
    } else {
        let opposite = (5. - 103.0_f64.sqrt()) / 2.;
        ("three-spheres", create_sphere(k, Point3::new(0., 5., 0.), 10.)?,
            Point3::new(2.5, 2.5, (81.0_f64 - 12.5).sqrt()),
            [Point3::new(2.5, y, 6.), Point3::new(y, 2.5, 6.), Point3::new(opposite, opposite, 6.)])
    };
    let mut body = boolean_intersection(k, lens, tool).map_err(|error| format!("Intersecting {name}: {error}"))?;
    let edges = picks.iter().map(|&point| pick(k, &body, point)).collect::<Result<Vec<_>, _>>()?;
    round(k, &mut body, &edges, 1.).map_err(|error| format!("Rounding {name}: {error}"))?;
    write_case(k, &mut body, name, center, 1., 1)
}

pub(super) fn pick(k: &Kernel, body: &Brep, point: Point3) -> Result<EdgeId, Box<dyn Error>> {
    body.edge_list().iter().copied().find(|&id| {
        edge_closest_point(k, body, id, point).is_ok_and(|c| c.closest.distance < 1e-6)
    }).ok_or_else(|| format!("Missing edge at {point:?}").into())
}

pub(super) fn round(k: &mut Kernel, body: &mut Brep, edges: &[EdgeId], radius: f64) -> Result<(), Box<dyn Error>> {
    round_radii(k, body, edges, &vec![radius; edges.len()])
}

pub(super) fn round_radii(k: &mut Kernel, body: &mut Brep, edges: &[EdgeId], radii: &[f64]) -> Result<(), Box<dyn Error>> {
    {
        let mut session = FilletSession::new(k, body)?;
        session.prepare_per_edge_constant_radius(k, edges, radii, &[FilletSurfaceGeneratorType::Circular], 1, 1.)?;
        session.create_corners(k, None)?;
        session.do_filleting(k, None)?;
    }
    stitch_and_orient(k, body, &StitchAndOrientOptions::default())?;
    body.refresh_cached_topology();
    if !check_brep(k, body, CheckLevel::Level2)?.lines().is_empty() {
        return Err("Native rounded body failed topology validation".into());
    }
    Ok(())
}

// The apex construction used by the upstream regular-apex regressions, with three steeper faces.
fn sharp_apex(k: &mut Kernel, apex: Point3, normals: &[Vec3; 3]) -> Result<(Brep, Vec<EdgeId>), Box<dyn Error>> {
    let mut body = create_box(k, Point3::new(0., 0., 0.), 20., 20., 30.)?;
    for &normal in normals {
        let tangent = normal.cross(if normal.x.abs() < 0.9 { Vec3::X } else { Vec3::Y });
        let u = tangent * (200. / tangent.length());
        let v = normal.cross(u);
        let points = [apex + u + v, apex - u + v, apex - u - v, apex + u - v];
        let mut sides = Vec::new();
        for i in 0..points.len() {
            sides.push(Curve::from(create_line_segment(points[i], points[(i + 1) % points.len()])?));
        }
        let refs: Vec<Option<&Curve>> = sides.iter().map(Some).collect();
        let cut = create_linear_sweep(k, &refs, normal, 400., true)?;
        body = boolean_difference(k, body, cut)?;
    }
    let mut edges = Vec::new();
    for i in 0..normals.len() {
        let tangent = normals[i].cross(normals[(i + 1) % normals.len()]);
        let sign = if tangent.z > 0. { -1. } else { 1. };
        let point = apex + tangent * (sign * 8. / tangent.length());
        edges.push(pick(k, &body, point)?);
    }
    Ok((body, edges))
}
