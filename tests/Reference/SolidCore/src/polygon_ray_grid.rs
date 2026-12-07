use std::collections::BTreeMap;

use solidcore::{
    Kernel, Result,
    geom::{
        a_object::CacheStore,
        attribute::{AttributeStore, ObjectKey},
        extent3d::Extent3d,
        grid::Grid,
        object::ObjectRef,
        vector3d::Vec3,
    },
    intersect::ray_tracer::{RayObject, RayTracer},
    math::BIG_DOUBLE,
    query::poly::{PolyBrep, PolyFaceId, PolyNotifyEnv, PolyObjectKind},
    topology::topology::Topology,
};

const TOLERANCE: f64 = 1.0e-5;

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let mut body = PolyBrep::new(&kernel, TOLERANCE);
    let region = body.add_region()?;
    let shell = body.add_shell(region)?;
    let bottom = body.add_face(&kernel, shell, TOLERANCE, None)?;
    add_loop(&kernel, &mut body, bottom, 2.0, &[[2., 2.], [8., 2.], [8., 8.], [2., 8.]])?;
    let upper = body.add_face(&kernel, shell, TOLERANCE, None)?;
    add_loop(&kernel, &mut body, upper, 6.0, &[[2., 2.], [8., 2.], [8., 4.], [4., 4.], [4., 8.], [2., 8.]])?;
    add_loop(&kernel, &mut body, upper, 6.0, &[[3., 3.], [3., 3.5], [3.5, 3.5], [3.5, 3.]])?;
    let reversed = body.add_face(&kernel, shell, TOLERANCE, None)?;
    add_loop(&kernel, &mut body, reversed, 8.0, &[[8., 2.], [8., 4.], [9., 4.], [9., 2.]])?;

    for (name, x, y) in [
        ("inside", 2.5, 5.), ("notch", 5., 5.), ("hole", 3.2, 3.2),
        ("hole-edge", 3., 3.2), ("outer-edge", 2., 4.), ("notch-corner", 4., 4.),
        ("loop-vertex", 3., 3.), ("tolerant-edge", 2. - 4e-6, 4.), ("outside-edge", 2. - 3e-5, 4.),
    ] {
        let inside = body.face_point_in_polygon(&kernel, upper, Vec3::new(x, y, 6.), true)?;
        println!("contains-{name}\t{}", u8::from(inside));
    }

    let faces = [bottom, upper, reversed];
    let bounds = Extent3d::from_bounds(0., 0., 0., 10., 10., 10.);
    let mut tracer = RayTracer::new(Grid::new(&bounds, [2, 2, 2])?, 1e-6, 1e-9);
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
    tracer.add_poly_brep_to_grid(&kernel, &mut body, &mut env, 1e-3)?;

    for (name, [x, y, z], [dx, dy, dz], max_distance, any_hit) in [
        ("nearest", [2.5, 5., 9.5], [0., 0., -1.], BIG_DOUBLE, false),
        ("behind", [2.5, 5., 4.], [0., 0., -1.], BIG_DOUBLE, false),
        ("short", [2.5, 5., 9.5], [0., 0., -1.], 3., false),
        ("at-limit", [2.5, 5., 9.5], [0., 0., -1.], 3.5, false),
        ("outside", [9., 5., 9.5], [0., 0., -1.], BIG_DOUBLE, false),
        ("parallel", [0.5, 5., 4.], [1., 0., 0.], BIG_DOUBLE, false),
        ("notch", [5., 5., 9.5], [0., 0., -1.], BIG_DOUBLE, false),
        ("hole", [3.2, 3.2, 9.5], [0., 0., -1.], BIG_DOUBLE, false),
        ("hole-edge", [3., 3.2, 9.5], [0., 0., -1.], BIG_DOUBLE, false),
        ("reversed", [8.5, 3., 9.5], [0., 0., -1.], BIG_DOUBLE, false),
        ("any", [2.5, 5., 4.], [0., 0., -1.], BIG_DOUBLE, true),
    ] {
        tracer.hit_any_thing = any_hit;
        let hit = tracer.fire_ray(&kernel, Vec3::new(x, y, z), Vec3::new(dx, dy, dz), max_distance)?;
        print!("ray-{name}\t{}", u8::from(hit.hits_something));
        if hit.hits_something {
            let Some(RayObject::PolyFace(0, face)) = hit.solution.objects[0] else { panic!("expected a polygon face"); };
            let index = faces.iter().position(|&candidate| candidate == face).unwrap();
            let p = hit.solution.start.parameters;
            print!("\t{index}");
            for value in [p[0], p[3], p[4], p[5], p[6], p[7], p[8]] {
                print!("\t{value:.17e}");
            }
        }
        println!();
    }
    Ok(())
}

fn add_loop(kernel: &Kernel, body: &mut PolyBrep, face: PolyFaceId, z: f64, xy: &[[f64; 2]]) -> Result<()> {
    let loop_id = body.start_poly_edge_loop(face)?;
    let points: Vec<_> = xy.iter().map(|&[x, y]| Vec3::new(x, y, z)).collect();
    for (i, &point) in points.iter().enumerate() {
        let vertex = body.add_vertex(kernel, point, TOLERANCE)?;
        body.add_poly_edge(kernel, loop_id, TOLERANCE, point, points[(i + 1) % points.len()], vertex)?;
    }
    body.finish_poly_edge_loop(loop_id)?;
    Ok(())
}
