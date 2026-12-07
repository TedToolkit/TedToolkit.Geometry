// Replays SolidCore's fork_4a58f3d_round_ending_on_a_cylinder regression.
use solidcore::{
    Brep, Kernel,
    blend::fillet_executive::api::fillet_edges,
    boolean::api_brep::boolean_intersection,
    kernel::UpstreamFixes,
    mass::integrator::properties::{brep_area, brep_volume_default, face_area},
    math::Point3,
    primitive::api_primitives::{create_box, create_cylinder},
    query::api_queries::edge_closest_point,
    surface::surface::p2::{CYLINDER_TYPE, PLANE_TYPE},
    topology::{
        EdgeId, FaceId, edge, face::p2 as face,
        brep::{p2::is_manifold_solid, validation::{CheckLevel, check_brep}},
    },
};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| measure().map_err(|err| err.to_string()))?
        .join().map_err(|_| "curved-end round probe panicked")??;
    Ok(())
}

fn measure() -> Result<(), Box<dyn Error>> {
    measure_fixture("cylinder-end", 0., 30., 1)?;
    measure_fixture("two-cylinder-ends", -30., 60., 2)
}

fn measure_fixture(key: &str, start: f64, length: f64, count: usize) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    for &name in UpstreamFixes::NAMES {
        *k.fixes.flag_mut(name).ok_or("missing upstream flag")? = true;
    }
    let block = create_box(&mut k, Point3::new(start, -5., 0.), length, 10., 10.)?;
    let cylinder = create_cylinder(&mut k, Point3::ZERO, 20., 10.)?;
    let mut body = boolean_intersection(&mut k, block, cylinder)?;
    let source_faces = body.face_list().len();
    let budget = 100. * body.tolerance();
    let old_area = brep_area(&k, &mut body, 1e-8)?;
    let old_volume = brep_volume_default(&k, &mut body, 1e-7)?;
    let target = Point3::new(10., -5., 10.);
    let selected = body.edge_list().iter().copied().filter_map(|id| {
        let hit = edge_closest_point(&k, &body, id, target).ok()?;
        Some((id, hit.closest.distance))
    }).min_by(|a, b| a.1.total_cmp(&b.1)).filter(|item| item.1 < 0.1).ok_or("missing source edge")?.0;

    fillet_edges(&mut k, &mut body, &[selected], 2., 1, 1, 0.)?;
    if !is_manifold_solid(&body)? || !check_brep(&mut k, &mut body, CheckLevel::Level2)?.lines().is_empty() {
        return Err("invalid curved-end result".into());
    }
    let mut ends = Vec::new();
    for &id in body.edge_list() {
        if let Some((round, cap)) = adjacent(&body, id)? {
            ends.push((id, round, cap));
        }
    }
    if ends.len() != count || ends.iter().any(|(_, face, _)| *face != ends[0].1) {
        return Err(format!("{key}: unexpected curved end topology").into());
    }
    let mut maximum = 0f64;
    for &(rib, _, cap) in &ends {
        let curve = edge::curve(&body, rib)?.ok_or("missing curved end geometry")?;
        let surface = face::surface(&body, cap)?.ok_or("missing cylindrical cap")?;
        let gap = curve.surface_max_distance_between(&k, &edge::interval(&body, rib)?, surface, &face::uv_domain(&body, cap)?, 0, None)?;
        maximum = maximum.max(gap.max_distance);
    }
    if maximum > budget {
        return Err("curved end exceeds its cap tolerance".into());
    }
    let added = body.face_list().len() as isize - source_faces as isize;
    let area = brep_area(&k, &mut body, 1e-8)? - old_area;
    let removed = old_volume - brep_volume_default(&k, &mut body, 1e-7)?;
    let inserted = face_area(&k, &mut body, ends[0].1, 1e-8)?;
    println!("{key}\t{added}\t{area:.17e}\t{removed:.17e}\t{inserted:.17e}\t{maximum:.17e}\t{budget:.17e}\t{count}");
    Ok(())
}

fn adjacent(body: &Brep, id: EdgeId) -> Result<Option<(FaceId, FaceId)>, Box<dyn Error>> {
    let mut round = None;
    let mut cap = None;
    for id in edge::faces(body, id, None)? {
        let surface = face::surface(body, id)?.ok_or("missing face surface")?;
        if surface.is_kind_of(CYLINDER_TYPE)? {
            cap = Some(id);
        } else if !surface.is_kind_of(PLANE_TYPE)? {
            round = Some(id);
        }
    }
    Ok(round.zip(cap))
}
