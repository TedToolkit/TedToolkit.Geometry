#[path = "trimmed_face_silhouettes.rs"]
#[allow(dead_code)]
mod fixture;

#[path = "projected_face_maximum.rs"]
#[allow(dead_code)]
mod prepared;

use solidcore::{
    Kernel, Result,
    geom::{global_solver::{SolutionRequested, SolverOperation}, vector2d::Vec2},
    intersect::topology_solver::p1::{LocalSolver, LocalSolverKind, TopologySolver},
    math::Vec3,
    surface::surface_cache::p1::{SurfaceCache, SurfaceCacheOptions},
    topology::{BrepId, brep_cache::{BrepObjects, CacheObject, arena_identity}},
};

fn main() -> Result<()> {
    let mut kernel = Kernel::default();
    let (brep, face, surface, _) = fixture::holed_bowl(&mut kernel)?;
    let base = BrepObjects { preparation: None, brep: &brep, brep_id: BrepId::from_index(0),
        cache: None, keys: &arena_identity, owner_of: &|_| None };
    let domain = brep.face(face)?.uv_domain;
    let cache = SurfaceCache::new(surface.clone(), domain, SurfaceCacheOptions::default());
    let objects = prepared::PreparedFaces { base, caches: [(face, cache)].into() };
    let normal = Vec3::new(1., 2., 3.) / 14_f64.sqrt();
    let views = [normal];
    let hole = surface.evaluate_point(&kernel, Vec2::new(0.5, 0.5))?;
    for (name, operation, target, initial_squared) in [
        ("closest", SolverOperation::ProjectedMinimize, hole, 1e20),
        ("farthest", SolverOperation::ProjectedMaximize, Vec3::new(-1., 2., 0.3), 0.),
    ] {
        let mut topology = TopologySolver::new(&kernel, &objects, operation, SolutionRequested::All, 1e-7,
            initial_squared, &views);
        let mut local = LocalSolver::new(LocalSolverKind::PointFace, false, None);
        local.set_point(target);
        local.solve_it(&kernel, &mut topology, None, Some(CacheObject::Surface(face)))?;

        let [answer] = topology.base.solutions.as_slice() else { panic!("expected one extremum for {name}"); };
        let uv = Vec2::new(answer.start.param(0)?, answer.start.param(1)?);
        let point = surface.evaluate_point(&kernel, uv)?;
        println!("{name}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            uv.x, uv.y, point.x, point.y, point.z, answer.start.solution_value);
    }
    Ok(())
}
