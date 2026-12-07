use solidcore::{
    Brep, EdgeId, Kernel, Point3,
    blend::{
        fillet_geom::p1::{FilletBrep, FilletSolverId},
        fillet_solver::p1::FilletSolver,
        fillet_standard_solver::p1::ConstantDistanceFs,
    },
    intersect::surface_intersector::p1::{SrfIndex, TsectPnt},
    primitive::api_primitives::{create_box, create_cylinder},
    topology::{edge, edgeuse::p1 as eu, face::p2 as face},
};
use std::error::Error;

const TOLERANCE: f64 = 1e-6;

fn main() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| capture().map_err(|error| error.to_string()))?
        .join().map_err(|_| "rail crossing worker panicked")??;
    Ok(())
}

fn capture() -> Result<(), Box<dyn Error>> {
    for (name, box_case, contact_on_top, far_end, distance) in [
        ("box-top-start", true, true, false, 0.18),
        ("box-top-end", true, true, true, 0.36),
        ("box-wall-start", true, false, false, 0.18),
        ("box-outside", true, true, false, 3.4),
        ("cylinder-seam", false, false, false, 0.4),
    ] {
        let mut k = Kernel::default();
        let mut body = if box_case {
            create_box(&mut k, Point3::ZERO, 3., 2., 1.)?
        } else {
            create_cylinder(&mut k, Point3::ZERO, 3., 2.)?
        };
        let (guide, side) = if box_case {
            let x = if far_end { 3. } else { 0. };
            let side_mid = if contact_on_top { Point3::new(x, 1., 1.) } else { Point3::new(x, 0., 0.5) };
            (find_edge(&k, &body, |p| near(p, Point3::new(1.5, 0., 1.)))?,
             find_edge(&k, &body, |p| near(p, side_mid))?)
        } else {
            (find_edge(&k, &body, |p| (p.z - 2.).abs() < 1e-9)?,
             find_edge(&k, &body, |p| (p.z - 1.).abs() < 1e-9)?)
        };
        let uses = edge::edgeuses(&body, guide, None, None)?;
        let guide_use = *uses.first().ok_or("missing guide use")?;
        let mut pseudo = FilletBrep::new();
        let mut ops = ConstantDistanceFs::from_edgeuse(
            &k, &mut body, &mut pseudo, FilletSolverId(0), TOLERANCE, 0.01, 0.007, distance, guide_use,
        )?;
        let (rail, side_use) = ops.solver.edgeuses.iter().enumerate().find_map(|(rail, guide_use)| {
            let rail_face = eu::face(&body, (*guide_use)?).ok().flatten()?;
            let uses = edge::edgeuses(&body, side, None, None).ok()?;
            uses.into_iter().find(|&use_| eu::face(&body, use_).ok().flatten() == Some(rail_face))
                .map(|use_| (rail, use_))
        }).ok_or("side edge never occurs on a guide support")?;
        let mut point = TsectPnt::default();
        let guess = edge::interval(&body, side)?.mid();
        let result = FilletSolver::rail_edgeuse_intersect(&mut ops, &k, &mut body, rail, side_use, guess, &mut point)
            .map_err(|error| format!("{name}: {error:?}"))?;
        let Some(_) = result else {
            if name != "box-outside" { return Err(format!("{name}: no crossing").into()); }
            println!("{name}\t0");
            continue;
        };
        if name == "box-outside" { return Err("crossing outside the bounded edge".into()); }
        let (a, b) = if rail == 0 { (SrfIndex::First, SrfIndex::Second) } else { (SrfIndex::Second, SrfIndex::First) };
        let ua = point.uv_pos(a);
        let ub = point.uv_pos(b);
        let s = &ops.solver.surface(rail)?.ok_or("missing offset surface")?.surface;
        let other = eu::face(&body, ops.solver.edgeuses[1 - rail].ok_or("missing paired use")?)?
            .ok_or("missing paired face")?;
        let pa = s.base_surface().evaluate_point(&k, ua)?;
        let sb = face::surface(&body, other)?.ok_or("missing paired surface")?;
        let pb = sb.evaluate_point(&k, ub)?;
        let center = s.surface.evaluate_point(&k, ua)?;
        print!("{name}\t1");
        for v in [pa.x, pa.y, pa.z, pb.x, pb.y, pb.z, center.x, center.y, center.z, ua.x, ua.y, ub.x, ub.y] {
            print!("\t{v:.17e}");
        }
        println!();
    }
    Ok(())
}

fn near(a: Point3, b: Point3) -> bool {
    (a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9 && (a.z - b.z).abs() < 1e-9
}

fn find_edge(k: &Kernel, body: &Brep, test: impl Fn(Point3) -> bool) -> Result<EdgeId, Box<dyn Error>> {
    for id in body.edges().ids() {
        let curve = edge::curve(body, id)?.ok_or("missing edge curve")?;
        if test(curve.evaluate_point(k, edge::interval(body, id)?.mid())?) {
            return Ok(id);
        }
    }
    Err("no edge at the expected position".into())
}
