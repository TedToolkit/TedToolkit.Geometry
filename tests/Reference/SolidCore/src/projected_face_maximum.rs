use std::collections::BTreeMap;
use solidcore::curve::curve::Curve;
use solidcore::geom::{extent1d::Extent1d, extent2d::Extent2d, global_solver::{SolutionRequested, SolverOperation},
    object::ShapeMember,
    tol::USE_DEFAULT, vector2d::Vec2};
use solidcore::intersect::topology_solver::p1::{LocalSolver, LocalSolverKind, TopologyObjects, TopologySolver};
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::surface::{plane::Plane, surface::Surface};
use solidcore::surface::surface::p1::SurfaceSolveContext;
use solidcore::surface::surface_cache::{
    face_context::FaceQueries, p1::{AltCacheKey, AltSrfCacheType, SurfaceCache, SurfaceCacheOptions},
};
use solidcore::topology::brep::{p2::ArenaNotifyState, p3::new_brep,
    p8::{create_face_from_surface, FaceBuildEnv}};
use solidcore::topology::{brep_cache::{arena_identity, BrepCache, BrepObjects, CacheObject},
    face::p1::create_oriented_trim_boundary, topology_traverser::Marks, Brep, BrepId, FaceId};
use solidcore::Result;

pub(crate) struct PreparedFaces<'a> {
    pub(crate) base: BrepObjects<'a>,
    pub(crate) caches: BTreeMap<FaceId, SurfaceCache<CacheObject>>,
}

struct CachedContext<'a>(&'a BTreeMap<FaceId, SurfaceCache<CacheObject>>);

impl SurfaceSolveContext<CacheObject> for CachedContext<'_> {
    fn build_surface_cache(&mut self, _: &Kernel, _: &Surface, handle: Option<CacheObject>)
        -> Result<SurfaceCache<CacheObject>> {
        let Some(CacheObject::Surface(face) | CacheObject::Face(face)) = handle else {
            panic!("projected face solver must identify the cached surface");
        };
        self.0[&face].map_handles(Ok)
    }
    fn face_queries(&self) -> Option<&dyn FaceQueries<CacheObject>> { None }
}

macro_rules! delegate {
    ($name:ident, $ret:ty) => {
        fn $name(&self, object: CacheObject) -> $ret { self.base.$name(object) }
    };
}

impl TopologyObjects<CacheObject> for PreparedFaces<'_> {
    fn surface_solve_context(&self) -> Option<Box<dyn SurfaceSolveContext<CacheObject> + '_>> {
        Some(Box::new(CachedContext(&self.caches)))
    }
    delegate!(brep_cache, Result<&BrepCache>);
    delegate!(curve, Result<&Curve>);
    delegate!(analytic_curve_handle, Option<CacheObject>);
    delegate!(vertex_point, Result<Vec3>);
    delegate!(vertex_tolerance, Result<f64>);
    delegate!(curve_edge, Result<Option<CacheObject>>);
    delegate!(edge_curve, Result<Option<CacheObject>>);
    delegate!(edge_interval, Result<Extent1d>);
    delegate!(edge_tolerance, Result<f64>);
    delegate!(surface_face, Result<Option<CacheObject>>);
    delegate!(face_surface, Result<CacheObject>);
    delegate!(surface, Result<&Surface>);
    delegate!(face_uv_domain, Result<Extent2d>);
    delegate!(face_tolerance, Result<f64>);
    delegate!(surface_owner, Result<Option<CacheObject>>);
    delegate!(shape_member, ShapeMember);
    delegate!(face_entity, Option<(&Brep, FaceId)>);
    fn object_zone_tol_3d(&self, k: &Kernel, object: CacheObject) -> Result<f64> {
        self.base.object_zone_tol_3d(k, object)
    }
}

fn main() -> Result<()> {
    for (name, target, view, tolerance) in [
        ("plane", Vec3::new(0.2, 0.3, 5.), Vec3::Z, 1e-5),
        ("zero-slack", Vec3::new(0.25, 0.5, -7.), Vec3::Z, 0.),
        ("tilted", Vec3::new(-0.3, 0.4, 2.), Vec3::new(0., 0.6, 0.8), 1e-5),
        ("tie", Vec3::new(0., 0., 1.), Vec3::Z, 1e-5),
    ] {
        let mut k = Kernel::default();
        let domain = Extent2d::from_bounds(-0.5, -0.5, 0.5, 0.5);
        let surface = Surface::from(Plane::new(Vec3::ZERO, Vec3::X, Vec3::Y, Vec2::new(1., 1.), &domain));
        let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
        let face = {
            let mut state = ArenaNotifyState::new(&b);
            let mut env = state.env(None);
            let mut marks = Marks::default();
            let mut fenv = FaceBuildEnv { env: &mut env, marks: &mut marks,
                this_face: &|f| arena_identity(CacheObject::Face(f)) };
            create_face_from_surface(&mut k, &mut b, Some(surface.clone()), &domain, &mut fenv)?
        };
        let boundary = create_oriented_trim_boundary(&k, &mut b, face, true, false, None, &|_| arena_identity(CacheObject::Face(face)))?;
        assert_eq!(boundary.curves.len(), 4);
        let base = BrepObjects { preparation: None, brep: &b, brep_id: BrepId::from_index(0),
            cache: None, keys: &arena_identity, owner_of: &|_| None };
        // These planes have no silhouette for the selected views. Supply that
        // empty cache while keeping the real face, trims and projected solver.
        let mut cache = SurfaceCache::new(surface.clone(), domain, SurfaceCacheOptions::default());
        let key = AltCacheKey { vec: Some(view), boolean: Some(false), ..AltCacheKey::default() };
        cache.add_curves_to_cache(AltSrfCacheType::TrimmedSilhouette,
            tolerance / view.length_squared().max(1.0), 20.0 * std::f64::consts::PI / 180.0,
            &key, Some(vec![]), Some(vec![]))?;
        let objects = PreparedFaces { base, caches: BTreeMap::from([(face, cache)]) };
        let view = [view];
        let mut solver = TopologySolver::new(&k, &objects, SolverOperation::ProjectedMaximize,
            SolutionRequested::Single, tolerance, 0., &view);
        let mut local = LocalSolver::new(LocalSolverKind::PointFace, false, None);
        local.set_point(target);
        local.solve_it(&k, &mut solver, None, Some(CacheObject::Surface(face)))?;
        let [answer] = solver.base.solutions.as_slice() else { panic!("expected one certified answer for {name}"); };
        let uv = Vec2::new(answer.start.param(0)?, answer.start.param(1)?);
        let point = surface.evaluate_point(&k, uv)?;
        println!("{name}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
            uv.x, uv.y, point.x, point.y, point.z, answer.start.solution_value);
    }
    Ok(())
}
