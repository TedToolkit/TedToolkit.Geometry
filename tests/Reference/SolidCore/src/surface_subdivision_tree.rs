use solidcore::{
    Kernel, Result,
    geom::{extent2d::Extent2d, tree::{AuxDataType, NodeData, NodeId, SplitDir}},
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net},
    surface::{surface::Surface, surface_cache::p1::{SurfaceCache, SurfaceCacheOptions}},
};

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let unit = || plane(1.0, &[0., 1.], &[0., 1.]);
    emit("single", &kernel, unit()?, SurfaceCacheOptions::default())?;
    emit("odd-grid", &kernel, plane(3.0, &[0., 0.2, 0.7, 1.], &[0., 0.4, 1.])?, SurfaceCacheOptions::default())?;
    emit("size", &kernel, unit()?, SurfaceCacheOptions {
        max_side_length_3d: 0.75, ..SurfaceCacheOptions::default()
    })?;
    emit("size-min-stop", &kernel, unit()?, SurfaceCacheOptions {
        max_side_length_3d: 0.1, min_side_length_3d: 1.1, ..SurfaceCacheOptions::default()
    })?;
    emit("aspect", &kernel, plane(4.0, &[0., 1.], &[0., 1.])?, SurfaceCacheOptions {
        aspect_ratio_3d: 2., ..SurfaceCacheOptions::default()
    })?;
    emit("chord", &kernel, bent()?, SurfaceCacheOptions {
        chord_height_tolerance: 0.18, ..SurfaceCacheOptions::default()
    })?;
    emit("turn", &kernel, bent()?, SurfaceCacheOptions {
        ang_tol_rad: 0.55, ..SurfaceCacheOptions::default()
    })?;
    Ok(())
}

fn plane(scale: f64, u: &[f64], v: &[f64]) -> Result<Surface> {
    let controls = u.iter().map(|x| v.iter().map(|y| CPoint::new(scale * x, *y, 0., NOW)).collect()).collect();
    let knots = |sites: &[f64]| [vec![sites[0]], sites.to_vec(), vec![sites[sites.len() - 1]]].concat();
    Ok(Surface::from(BSplineSurface::from_nurb(Net::new(controls, 1, 1, knots(u), knots(v))?, false)))
}

fn bent() -> Result<Surface> {
    let controls = [[0., 0.], [0.5, 0.], [1., 1.]].into_iter()
        .map(|[x, z]| vec![CPoint::new(x, 0., z, NOW), CPoint::new(x, 1., z, NOW)]).collect();
    Ok(Surface::from(BSplineSurface::from_nurb(
        Net::new(controls, 2, 1, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.])?, false)))
}

fn emit(name: &str, k: &Kernel, surface: Surface, options: SurfaceCacheOptions) -> Result<()> {
    let uv = Extent2d::from_bounds(0., 0., 1., 1.);
    let mut cache = SurfaceCache::<u32>::new(surface, uv, options);
    cache.set_surface_handle(Some(7));
    cache.build_tree(k, false)?;
    let tree = cache.tree().unwrap();
    print!("{name}\t{}", tree.nodes().len());
    let mut pending = vec![tree.top_node().unwrap()];
    while let Some(id) = pending.pop() {
        emit_node(&cache, id)?;
        let node = tree.node(id)?;
        if let Some(second) = node.child2 {
            pending.push(second);
        }
        if let Some(first) = node.child1 {
            pending.push(first);
        }
    }
    println!();
    Ok(())
}

fn emit_node(cache: &SurfaceCache<u32>, id: NodeId) -> Result<()> {
    let node = cache.tree().unwrap().node(id)?;
    let NodeData::Surface(meta) = node.data else { panic!("expected surface data"); };
    let domain = cache.aux(id)?.uv_domain;
    let lo = domain.min();
    let hi = domain.max();
    let patch = u8::from(node.aux_type == AuxDataType::BezierSurface);
    let split = if node.child1.is_none() { 0 } else if meta.split_dir == SplitDir::U { 1 } else { 2 };
    print!("\t{patch}\t{split}");
    let a = node.bbox.min();
    let b = node.bbox.max();
    for value in [lo.x, lo.y, hi.x, hi.y, a.x, a.y, a.z, b.x, b.y, b.z] {
        print!("\t{value:.17e}");
    }
    Ok(())
}
