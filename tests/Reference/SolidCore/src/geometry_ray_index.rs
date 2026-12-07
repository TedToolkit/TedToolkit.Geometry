#[path = "trimmed_face_silhouettes.rs"]
#[allow(dead_code)]
mod fixture;

use std::collections::BTreeMap;

use solidcore::{
    Kernel, Result,
    geom::{
        a_object::CacheStore,
        attribute::{AttributeStore, ObjectKey},
        extent2d::Extent2d,
        extent3d::Extent3d,
        grid::{ElementId, Grid, GridItem},
        object::ObjectRef,
        vector2d::Vec2,
    },
    intersect::ray_tracer::{RayObject, RayTracer},
    math::{BIG_DOUBLE, Vec3},
    query::{
        face::p2::{BrepCacheFace, face_cache_tree, face_surface_cache},
        poly::{PolyBrep, PolyNotifyEnv, PolyObjectKind},
    },
    surface::{plane::Plane, surface::Surface},
    topology::topology::Topology,
};

fn main() -> Result<()> {
    let mut kernel = Kernel::default();
    mixed(&kernel)?;
    let (mut body, face, surface, _) = fixture::holed_bowl(&mut kernel)?;
    let mut lease = face_surface_cache(&kernel, &mut body, face)?;
    face_cache_tree(&kernel, &mut body, face, &mut lease.cache)?;
    lease.cache.base_mut().point_test_enabled = true;
    lease.cache.base_mut().face_was_modified = false;
    for (name, u, v) in [
        ("inside", 0.25, 0.3), ("hole", 0.5, 0.5), ("hole-rim", 0.42, 0.5),
        ("outer-rim", 0.08, 0.3), ("outside", 0.04, 0.3),
    ] {
        let uv = Vec2::new(u, v);
        let mut adapter = BrepCacheFace { b: &mut body, f: face };
        let (accepted, object) = lease.cache.point_test_in(&kernel, &mut adapter, uv, None)?;
        assert_eq!(accepted, object.is_some());
        print!("trim-{name}\t{}", u8::from(accepted));
        if accepted {
            let p = surface.evaluate_point(&kernel, uv)?;
            for value in [u, v, p.x, p.y, p.z] {
                print!("\t{value:.17e}");
            }
        }
        println!();
    }
    lease.release();
    Ok(())
}

fn mixed(kernel: &Kernel) -> Result<()> {
    let tolerance = 1e-5;
    let mut poly = PolyBrep::new(kernel, tolerance);
    let region = poly.add_region()?;
    let shell = poly.add_shell(region)?;
    let face = poly.add_face(kernel, shell, tolerance, None)?;
    let points = [
        Vec3::new(0., 0., 1.), Vec3::new(2., 0., 1.),
        Vec3::new(2., 1., 1.), Vec3::new(0., 1., 1.),
    ];
    let loop_id = poly.start_poly_edge_loop(face)?;
    for (index, &point) in points.iter().enumerate() {
        let vertex = poly.add_vertex(kernel, point, tolerance)?;
        poly.add_poly_edge(kernel, loop_id, tolerance, point, points[(index + 1) % points.len()], vertex)?;
    }
    poly.finish_poly_edge_loop(loop_id)?;
    let surface = Surface::from(Plane::new(Vec3::new(0., 0., 2.), Vec3::X, Vec3::Y, Vec2::new(1., 1.),
        &Extent2d::from_bounds(0., 0., 1., 1.)));
    let bounds = Extent3d::from_bounds(-1., -1., -1., 3., 2., 4.);
    let mut tracer = RayTracer::new(Grid::new(&bounds, [3, 4, 5])?, 1e-4, 1e-8);
    tracer.add_surface_to_grid(kernel, &surface)?;
    let mut records = BTreeMap::<ObjectKey, Topology>::new();
    let mut attributes = AttributeStore::new();
    let mut caches = CacheStore::<()>::new();
    let mut env = PolyNotifyEnv {
        records: &mut records,
        attributes: &mut attributes,
        caches: &mut caches,
        context: None,
        this: ObjectRef { type_code: PolyObjectKind::Brep.type_code(), key: ObjectKey(1) },
    };
    tracer.add_poly_brep_to_grid(kernel, &mut poly, &mut env, 1e-3)?;

    for (name, x, z, dz, limit, any, skip) in [
        ("spline", 0.35, 3., -1., BIG_DOUBLE, false, None),
        ("polygon", 0.35, 0., 1., BIG_DOUBLE, false, None),
        ("outside-spline", 1.5, 3., -1., BIG_DOUBLE, false, None),
        ("skip-spline", 0.35, 3., -1., BIG_DOUBLE, false, Some(1)),
        ("skip-polygon", 0.35, 0., 1., BIG_DOUBLE, false, Some(2)),
        ("short", 0.35, 3., -1., 0.75, false, None),
        ("miss", 2.5, 3., -1., BIG_DOUBLE, false, None),
        ("any-polygon", 1.5, 3., -1., BIG_DOUBLE, true, None),
        ("any-spline", 0.35, 3., -1., BIG_DOUBLE, true, None),
    ] {
        tracer.hit_any_thing = any;
        tracer.skip_element = skip.map(|kind| {
            let index = tracer.grid().elements().iter().position(|entry| {
                matches!((kind, entry.item()), (1, GridItem::Surface(_)) | (2, GridItem::Polygon(_)))
            }).unwrap();
            ElementId(index)
        });
        let hit = tracer.fire_ray(kernel, Vec3::new(x, 0.6, z), Vec3::new(0., 0., dz), limit)?;
        let kind = if hit.hits_something {
            match hit.solution.objects[0] {
                Some(RayObject::Surface(0)) => 1,
                Some(RayObject::PolyFace(0, found)) if found == face => 2,
                _ => panic!("unexpected mixed ray hit"),
            }
        } else { 0 };
        print!("mix-{name}\t{kind}");
        if kind != 0 {
            let p = hit.solution.start.parameters;
            for value in [p[0], p[3], p[4], p[5], p[6], p[7], p[8]] {
                print!("\t{value:.17e}");
            }
            if kind == 1 {
                print!("\t{:.17e}\t{:.17e}", p[1], p[2]);
            }
        }
        println!();
    }
    Ok(())
}
