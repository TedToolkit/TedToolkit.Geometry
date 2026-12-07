use solidcore::{
    Kernel, Result,
    geom::{
        extent2d::Extent2d, extent3d::Extent3d,
        grid::{Grid, GridItem, HierarchyElement, SurfaceGridElement},
        polar_box::PolarBox, pseudo_box::PseudoBox,
        tree::{AuxDataType, NodeClass, NodeData, SurfaceAux, Tree, TreeNode},
        vector2d::Vec2,
    },
    intersect::ray_tracer::RayTracer,
    math::{BIG_DOUBLE, Vec3},
    nurbs::{b_spline_surface::BSplineSurface, math::{CPoint, NOW}, srf_basic::Surface as Net},
    surface::{plane::Plane, surface::Surface, surface::p2::surface_cache},
};

fn main() -> Result<()> {
    let k = Kernel::default();
    let bounds = Extent3d::from_bounds(-1., -1., -1., 2., 2., 4.);
    let plane = surface(0.);
    let cap = surface(1.);

    let mut grid = Grid::new(&bounds, [4, 4, 4])?;
    let mut cache = surface_cache(&k, &plane, Some(3u32))?;
    let tree = cache.get_tree(&k)?;
    let top = tree.node(tree.top_node().unwrap())?.bbox;
    let id = grid.add_hierarchy_element(HierarchyElement::new_surface(3, 0.05), &top)?;
    grid.expand_hierarchy(&k, id, &mut cache)?;
    let [entry] = grid.elements() else { panic!("unit plane should have one patch"); };
    let GridItem::Surface(leaf) = entry.item() else { panic!("expected a surface leaf"); };
    emit_leaf("plane-leaf", leaf, entry.bounding_box());

    let mut tree = Tree::<u32>::new(None);
    let whole = Extent3d::from_bounds(0., 0., 0., 1., 1., 0.);
    let left = Extent3d::from_bounds(0., 0., 0., 0.5, 1., 0.);
    let right = Extent3d::from_bounds(0.5, 0., 0., 1., 1., 0.);
    let mut make = |parent, bbox, node_class| tree.add_node(TreeNode {
        parent, bbox, aux_type: AuxDataType::BezierSurface,
        data: NodeData::Surface(SurfaceAux { node_class, ..SurfaceAux::default() }),
        ..TreeNode::new()
    });
    let root = make(None, whole, NodeClass::Unknown);
    let a = make(Some(root), left, NodeClass::Inside);
    let b = make(Some(root), right, NodeClass::Outside);
    tree.node_mut(root)?.child1 = Some(a);
    tree.node_mut(root)?.child2 = Some(b);
    tree.set_top_node(Some(root));
    let mut trimmed = Grid::new(&bounds, [4, 4, 4])?;
    let id = trimmed.add_hierarchy_element(HierarchyElement::new_surface(9, 0.05), &whole)?;
    trimmed.expand_hierarchy_with(id, &tree, |owner, node| {
        assert_eq!(node, a);
        leaf_data(&k, &plane, owner, Extent2d::from_bounds(0., 0., 0.5, 1.), left)
    })?;
    let [entry] = trimmed.elements() else { panic!("only the inside leaf should be registered"); };
    let GridItem::Surface(leaf) = entry.item() else { panic!("expected a surface leaf"); };
    emit_leaf("trimmed-leaf", leaf, entry.bounding_box());

    let mut tracer = RayTracer::new(Grid::new(&bounds, [4, 4, 4])?, 1e-4, 1e-8);
    tracer.add_surface_to_grid(&k, &plane)?;
    tracer.add_surface_to_grid(&k, &cap)?;
    for (name, origin, direction, limit) in [
        ("ray-nearest", Vec3::new(0.3, 0.6, 3.), -Vec3::Z, BIG_DOUBLE),
        ("ray-reverse", Vec3::new(0.3, 0.6, -0.75), Vec3::Z, BIG_DOUBLE),
        ("ray-limit", Vec3::new(0.3, 0.6, 3.), -Vec3::Z, 1.9),
        ("ray-miss", Vec3::new(1.5, 0.6, 3.), -Vec3::Z, BIG_DOUBLE),
    ] {
        emit_ray(name, &k, &mut tracer, origin, direction, limit)?;
    }

    let control = |i: usize, j: usize| CPoint::new(i as f64 / 2., j as f64 / 2.,
        f64::from((i == 2) as u8 + (j == 2) as u8), NOW);
    let controls = (0..3).map(|i| (0..3).map(|j| control(i, j)).collect()).collect();
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let bowl = Surface::from(BSplineSurface::from_nurb(Net::new(controls, 2, 2, knots.clone(), knots)?, false));
    let mut curved = RayTracer::new(Grid::new(&bounds, [4, 4, 4])?, 1e-4, 1e-8);
    curved.add_surface_to_grid(&k, &bowl)?;
    emit_ray("ray-curved", &k, &mut curved, Vec3::new(0.4, 0.25, 3.), -Vec3::Z, BIG_DOUBLE)?;
    Ok(())
}

fn surface(z: f64) -> Surface {
    Surface::from(Plane::new(Vec3::new(0., 0., z), Vec3::X, Vec3::Y, Vec2::new(1., 1.),
        &Extent2d::from_bounds(0., 0., 1., 1.)))
}

fn leaf_data(k: &Kernel, surface: &Surface, owner: u32, domain: Extent2d, bounds: Extent3d)
    -> Result<SurfaceGridElement<u32>> {
    SurfaceGridElement::from_leaf_data(k, owner, surface, &domain, &bounds, &PseudoBox::from_extent3d(&bounds),
        &PolarBox::from_vector(Vec3::Z))
}

fn emit_leaf(name: &str, leaf: SurfaceGridElement<u32>, registered: &Extent3d) {
    let (lo, hi) = (leaf.uv_domain.min(), leaf.uv_domain.max());
    print!("{name}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{}", leaf.surface, lo.x, lo.y, hi.x, hi.y,
        leaf.polar_box.state().code());
    for p in [leaf.bbox.min(), leaf.bbox.max(), registered.min(), registered.max(),
        leaf.mid_point, leaf.mid_du, leaf.mid_dv, leaf.mid_normal] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
    }
    println!();
}

fn emit_ray(name: &str, k: &Kernel, tracer: &mut RayTracer<'_>, origin: Vec3, direction: Vec3, limit: f64) -> Result<()> {
    let hit = tracer.fire_ray(k, origin, direction, limit)?;
    print!("{name}\t{}", u8::from(hit.hits_something));
    if hit.hits_something {
        for value in &hit.solution.start.parameters[..9] {
            print!("\t{value:.17e}");
        }
    }
    println!();
    Ok(())
}
