// Replays the constructions in solidcore/tests/issue_2403_chain_over_end_curve.rs.
use solidcore::{
    Brep, Kernel,
    blend::{fillet_executive::session::FilletSession, fillet_solver::p1::FilletSurfaceGeneratorType},
    boolean::api_brep::{boolean_difference, boolean_union},
    eval::{Surface as EvalSurface, SurfaceEval},
    geom::global_solver::SolverOperation,
    math::{BIG_DOUBLE, Point3},
    primitive::api_primitives::{create_box, create_cylinder},
    query::api_queries::get_edges,
    topology::{EdgeId, edge, brep::p5::{StitchAndOrientOptions, stitch_and_orient}},
};
use solidcore_convert::brep::to_record;
use solidcore_record::brep::Surface;
use std::error::Error;

const TIP: f64 = 62. + 1. / 6.;
const WALL: f64 = 21.;
const RADIUS: f64 = 2.;
const TOP: [f64; 3] = [20., -21., 10.];
const ARC: [f64; 3] = [47.3174, -6.1508, 10.];
const UPRIGHT: [f64; 3] = [41.1667, -21., 5.];

pub fn run() -> Result<(), Box<dyn Error>> {
    let mid = RADIUS / 2.0_f64.sqrt();
    let front_end = [TIP - 23. + mid, -21., 8. + mid];
    let y = -19. - mid;
    let radial_y = y + WALL;
    let wall_end = [TIP - (WALL * WALL - radial_y * radial_y).sqrt(), y, 8. + mid];
    for (key, first, chain) in [("torus-plane", ARC, [TOP, front_end, UPRIGHT]),
        ("cylinder-cylinder", TOP, [UPRIGHT, wall_end, ARC])] {
        let mut k = Kernel::default();
        for &name in solidcore::kernel::UpstreamFixes::NAMES {
            *k.fixes.flag_mut(name).ok_or("Unknown fix")? = true;
        }
        let cut = TIP - WALL;
        let plate = create_box(&mut k, Point3::new(0., -WALL, 0.), cut, WALL, 10.)?;
        let corner = create_box(&mut k, Point3::new(cut, -WALL, 0.), WALL, WALL, 10.)?;
        let disk = create_cylinder(&mut k, Point3::new(TIP, -WALL, 0.), WALL, 10.)?;
        let corner = boolean_difference(&mut k, corner, disk)?;
        let mut body = boolean_union(&mut k, plate, corner)?;
        round(&mut k, &mut body, &[first])?;
        round(&mut k, &mut body, &chain)?;
        let center = Point3::new(TIP - (23.0_f64 * 23. - RADIUS * RADIUS).sqrt(), -19., 8.);
        let (record, _) = to_record(&mut k, &mut body)?;
        let face = record.faces.iter().find(|face| {
            matches!(face.surface, Surface::BallPatch { center: c, radius }
                if (radius - RADIUS).abs() < 1e-10 && center.distance(Point3::new(c[0], c[1], c[2])) < 1e-7)
        }).ok_or("Missing native ball triangle")?;
        let Surface::RationalSpline { u_knots, v_knots, homogeneous } = face.nurbs.as_ref().ok_or("Missing form")? else {
            return Err("Expected rational ball patch".into());
        };
        let eval = SurfaceEval::new(&EvalSurface::RationalSpline {
            u_knots: u_knots.clone(), v_knots: v_knots.clone(), homogeneous: homogeneous.clone(),
        })?;
        let (u0, u1) = (u_knots[0], *u_knots.last().ok_or("Missing U knots")?);
        let (v0, v1) = (v_knots[0], *v_knots.last().ok_or("Missing V knots")?);
        let at = |s, t| eval.point([u0 + s * (u1 - u0), v0 + t * (v1 - v0)])
            .map(|p| Point3::new(p.x, p.y, p.z)).ok_or("Missing ball point");
        let (a, b, c, d) = (at(0., 0.)?, at(1., 0.)?, at(1., 1.)?, at(0., 1.)?);
        let (transpose, reverse) = if a.distance(b) <= 1e-10 { (false, false) }
            else if c.distance(d) <= 1e-10 { (false, true) }
            else if a.distance(d) <= 1e-10 { (true, false) }
            else if b.distance(c) <= 1e-10 { (true, true) }
            else { return Err("Native ball patch has no single collapsed side".into()); };
        let sample = |s, v: f64| {
            let v = if reverse { 1. - v } else { v };
            if transpose { at(v, s) } else { at(s, v) }
        };
        print!("{key}");
        for p in [center, sample(0., 0.)?, sample(0., 1.)?, sample(1., 1.)?] {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
        for (u, v) in [(0.1, 0.25), (0.37, 0.68), (0.64, 0.21), (0.82, 0.89), (1., 1.)] {
            let t = if reverse { 1. - v } else { v };
            let (s, t) = if transpose { (t, u) } else { (u, t) };
            let (p, du, dv) = eval.derivs(u0 + s * (u1 - u0), v0 + t * (v1 - v0)).ok_or("Missing ball jet")?;
            let (du, dv) = (du * (u1 - u0), dv * (v1 - v0));
            let (ds, dt) = if transpose { (dv, du) } else { (du, dv) };
            let dt = dt * if reverse { -1. } else { 1. };
            print!("\t{u:.17e}\t{v:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
            for d in [ds, dt] {
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", d.x, d.y, d.z);
            }
        }
        println!();
    }
    Ok(())
}

fn round(k: &mut Kernel, body: &mut Brep, picks: &[[f64; 3]]) -> Result<(), Box<dyn Error>> {
    let edges = picks.iter().map(|p| pick_edge(k, body, Point3::new(p[0], p[1], p[2]))).collect::<Result<Vec<EdgeId>, _>>()?;
    {
        let mut session = FilletSession::new(k, body)?;
        let sizes = vec![RADIUS; edges.len()];
        let sections = vec![FilletSurfaceGeneratorType::Circular; edges.len()];
        session.prepare_per_edge_constant_radius(k, &edges, &sizes, &sections, 1, 1.0)?;
        session.do_fillet(k)?;
    }
    stitch_and_orient(k, body, &StitchAndOrientOptions::default())?;
    Ok(())
}

fn pick_edge(k: &Kernel, body: &Brep, point: Point3) -> Result<EdgeId, Box<dyn Error>> {
    let mut best = None;
    for id in get_edges(body)? {
        let Some(curve) = edge::curve(body, id)? else { continue; };
        let interval = edge::interval(body, id)?;
        let d = curve.drop_point(k, &interval, point, None, BIG_DOUBLE, None, SolverOperation::Minimize)?;
        if d.success && d.distance < 0.05 && best.is_none_or(|(_, distance)| d.distance < distance) {
            best = Some((id, d.distance));
        }
    }
    best.map(|(edge, _)| edge).ok_or_else(|| format!("No edge at {point:?}").into())
}
