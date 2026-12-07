#[path = "projected_face_maximum.rs"]
#[allow(dead_code)]
mod prepared;

use prepared::PreparedFaces;
use solidcore::blend::fillet_section::station::{as_b_spline, Nurbs};
use solidcore::geom::{a_object::BREP_TYPE, extent2d::Extent2d,
    global_solver::{SolutionRequested, SolverOperation}, tol::USE_DEFAULT, vector2d::Vec2};
use solidcore::intersect::topology_solver::{
    p1::{LocalSolver, LocalSolverKind, TopologySolver}, p2::TopologySolveOptions,
};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net};
use solidcore::surface::{sphere::{Sphere, SphereOptions}, surface::Surface,
    surface_cache::p1::{AltCacheKey, AltSrfCacheType, SurfaceCache, SurfaceCacheOptions}};
use solidcore::topology::{
    brep::{p2::ArenaNotifyState, p3::new_brep, p8::{create_face_from_surface, FaceBuildEnv}},
    brep_cache::{arena_identity, BrepCache, BrepObjects, CacheObject, CacheSource},
    face::p1::create_oriented_trim_boundary, topology_traverser::Marks, BrepId,
};
use solidcore::Result;
use std::collections::BTreeMap;

const TOLERANCE: f64 = 1e-8;
const VIEW: [Vec3; 1] = [Vec3::Z];

fn main() -> Result<()> {
    let k = Kernel::default();
    let wall = Surface::from(BSplineSurface::from_nurb(Net::new(
        [[1., 0.], [1.8, 0.5], [0.6, 1.]].into_iter()
            .map(|[x, z]| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 1., z, NOW)]).collect(),
        2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, false));
    emit_net("wall-net", &k, &wall)?;
    solve("wall", vec![wall], Vec3::new(0., 0.1, 4.), false)?;

    let full = sphere(&k, 0., 0.5, -60.)?;
    let band = sphere(&k, 0., 0.5, 15.)?;
    let larger = sphere(&k, 0.1, 0.6, -60.)?;
    emit_net("sphere-net", &k, &full)?;
    emit_net("sphere-band-net", &k, &band)?;
    emit_net("larger-net", &k, &larger)?;
    let target = Vec3::new(0.2, 0.3, 2.);
    solve("sphere", vec![full.clone()], target, false)?;
    solve("sphere-band", vec![band], target, false)?;
    let body_target = Vec3::new(1e-6, 0., 2.);
    solve("body-forward", vec![full.clone(), larger.clone()], body_target, true)?;
    solve("body-reversed", vec![larger, full.clone()], body_target, true)?;
    solve("body-seam", vec![full], Vec3::new(0.25, 0., 2.), true)?;
    Ok(())
}

fn sphere(k: &Kernel, x: f64, radius: f64, latitude: f64) -> Result<Surface> {
    let mut sphere = Sphere::new(k, Vec3::new(x, 0., -1.), Vec3::X, Vec3::Y,
        Extent2d::from_bounds(0., latitude, 360., 60.), radius, SphereOptions::default())?;
    sphere.make_nurb(k)?;
    Ok(Surface::from(sphere))
}

fn solve(name: &str, surfaces: Vec<Surface>, query: Vec3, whole: bool) -> Result<()> {
    let mut k = Kernel::default();
    let mut brep = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let mut faces = Vec::new();
    let mut caches = BTreeMap::new();
    for surface in &surfaces {
        let domain = surface.natural_uv_domain_with_nurb(&k)?;
        let face = {
            let mut state = ArenaNotifyState::new(&brep);
            let mut env = state.env(None);
            let mut marks = Marks::default();
            let mut fenv = FaceBuildEnv { env: &mut env, marks: &mut marks,
                this_face: &|f| arena_identity(CacheObject::Face(f)) };
            create_face_from_surface(&mut k, &mut brep, Some(surface.clone()), &domain, &mut fenv)?
        };
        let boundary = create_oriented_trim_boundary(&k, &mut brep, face, true, false, None,
            &|_| arena_identity(CacheObject::Face(face)))?;
        assert_eq!(boundary.curves.len(), 4, "{name}");
        faces.push(face);

        // This query uses the complete rectangular chart, so the native traces
        // on that chart are the silhouette hints for the bounded face.
        let mut cache = SurfaceCache::new(surface.clone(), domain, SurfaceCacheOptions::default());
        let angle_tol = 20.0 * std::f64::consts::PI / 180.;
        let (curves, uv) = surface.create_silhouette_curves_with_cache(
            &k, &mut cache, &domain, VIEW[0], false, Some(TOLERANCE), Some(angle_tol))?;
        let key = AltCacheKey { vec: Some(VIEW[0]), boolean: Some(false), ..AltCacheKey::default() };
        cache.add_curves_to_cache(AltSrfCacheType::TrimmedSilhouette, TOLERANCE, angle_tol, &key, Some(curves), Some(uv))?;
        caches.insert(face, cache);
    }
    let mut tree = BrepCache::new(BREP_TYPE)?;
    if whole {
        tree.build_trees(&k, CacheSource::Brep(&brep), |object| object, &arena_identity)?;
    }
    let base = BrepObjects { preparation: None, brep: &brep, brep_id: BrepId::from_index(0),
        cache: whole.then_some(&tree), keys: &arena_identity, owner_of: &|_| None };
    let objects = PreparedFaces { base, caches };
    let solutions = if whole {
        TopologySolver::brep_point_solve(&k, &objects, Some(CacheObject::Brep), query, TopologySolveOptions {
            operation: SolverOperation::ProjectedMaximize, requested: SolutionRequested::Single,
            tolerance_3d: TOLERANCE, best_answer_so_far_sq: 0., opt_vectors: &VIEW,
        })?
    } else {
        let mut topology = TopologySolver::new(&k, &objects, SolverOperation::ProjectedMaximize,
            SolutionRequested::Single, TOLERANCE, 0., &VIEW);
        let mut local = LocalSolver::new(LocalSolverKind::PointFace, false, None);
        local.set_point(query);
        local.solve_it(&k, &mut topology, None, Some(CacheObject::Surface(faces[0])))?;
        topology.base.solutions
    };
    let [answer] = solutions.as_slice() else { panic!("expected one answer for {name}"); };
    if whole {
        println!("{name}\t{:.17e}", answer.start.solution_value);
    } else {
        let uv = Vec2::new(answer.start.param(0)?, answer.start.param(1)?);
        let point = surfaces[0].evaluate_point(&k, uv)?;
        println!("{name}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            uv.x, uv.y, point.x, point.y, point.z, answer.start.solution_value);
    }
    Ok(())
}

fn emit_net(name: &str, k: &Kernel, surface: &Surface) -> Result<()> {
    let spline = as_b_spline(k, surface)?.unwrap();
    let net = Nurbs::of(&spline)?;
    print!("{name}\t{}\t{}\t{}\t{}", net.p, net.q, net.u.len(), net.v.len());
    for value in net.u.iter().chain(&net.v).chain(&net.pw) {
        print!("\t{value:.17e}");
    }
    println!();
    Ok(())
}
