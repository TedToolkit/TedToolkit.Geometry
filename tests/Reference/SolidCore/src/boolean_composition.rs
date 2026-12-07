use solidcore::{Brep, Kernel, Vec3,
    boolean::{api_brep::{Boolean2dOutcome, boolean_2d}, merge::p3::{DependencyMerge, boolean_lists, boolean_trees, merge_breps}},
    mass::integrator::properties::{brep_volume_default, face_area},
    geom::extent2d::Extent2d, math::Vec2,
    primitive::{api_primitives::create_box, primitive_creation::p1::Boolean2d},
    surface::{plane::Plane, surface::Surface}, topology::{brep::sheet::sheet_on, edge}};

pub(super) fn run() {
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let mut operands: Vec<_> = [(0., 2.), (1., 2.), (0., 3.), (10., 2.), (11., 2.), (20., 1.)].into_iter()
        .map(|(x, width)| Some(cube(&mut k, x, width))).collect();
    boolean_trees(&mut k, &mut operands, &[2, 1, -3, 0, 3, 4, -2, 2], None, &mut DependencyMerge::default()).unwrap();
    let mut data = vec![operands.len() as f64];
    for result in operands {
        observe(&k, result, &mut data);
    }
    super::row("boolean-postfix-forest", data);

    let mut operands = vec![cube(&mut k, 0., 1.), cube(&mut k, 1., 1.), cube(&mut k, 0., 3.)];
    let result = merge_breps(&mut k, &mut operands, 2, None, &mut DependencyMerge::default()).unwrap();
    let mut data = Vec::new();
    observe(&k, Some(result), &mut data);
    super::row("boolean-reverse-fold", data);

    let mut data = Vec::new();
    for operation in 0..=4 {
        let result = boolean_lists(&mut k, &[], &[square(0., 0.)], &[], &[square(0.5, 0.)], operation, None).unwrap();
        assert!(result.breps.is_empty());
        let mut spans: Vec<_> = result.surfaces.iter().map(|surface| {
            let domain = surface.natural_uv_domain_with_nurb(&k).unwrap();
            let first = surface.evaluate_point(&k, domain.min()).unwrap();
            let last = surface.evaluate_point(&k, domain.max()).unwrap();
            assert_eq!([first.y, last.y, first.z, last.z], [0., 1., 0., 0.]);
            (first.x, last.x)
        }).collect();
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        data.push(spans.len() as f64);
        data.extend(spans.into_iter().flat_map(|(first, last)| [first, last]));
    }
    super::row("boolean-planar-sheet-lists", data);
    let separated = boolean_lists(&mut k, &[], &[square(0., 0.)], &[], &[square(0., 1.)], 1, None);
    super::row("boolean-planar-sheet-rejects-separated-planes", [f64::from(separated.is_err())]);

    let (a, _) = sheet_on(&mut k, square(0., 0.), 1e-5).unwrap();
    let (b, _) = sheet_on(&mut k, square(0.5, 0.), 1e-5).unwrap();
    let Boolean2dOutcome::Result(mut merged) = boolean_2d(&mut k, a, b, Boolean2d::Merge).unwrap() else {
        panic!("The native planar merge did not assign a result");
    };
    let mut data = vec![merged.face_list().len() as f64, merged.edge_list().len() as f64,
        merged.vertex_list().len() as f64, merged.shells().iter().count() as f64];
    let ids = merged.face_list().to_vec();
    let mut areas: Vec<_> = ids.into_iter().map(|id| face_area(&k, &mut merged, id, 1e-7).unwrap()).collect();
    areas.sort_by(f64::total_cmp);
    data.extend(areas);
    for &id in merged.edge_list() {
        if edge::faces(&merged, id, None).unwrap().len() == 2 {
            let from = merged.vertex(edge::start_vertex(&merged, id).unwrap().unwrap()).unwrap().point;
            let to = merged.vertex(edge::end_vertex(&merged, id).unwrap().unwrap()).unwrap().point;
            data.extend([from.x, to.x, from.y.min(to.y), from.y.max(to.y)]);
        }
    }
    super::row("boolean-planar-merge-partitions", data);
}

fn square(x: f64, z: f64) -> Surface {
    Surface::from(Plane::new(Vec3::new(x, 0., z), Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.),
        Vec2::new(1., 1.), &Extent2d::from_bounds(0., 0., 1., 1.)))
}

fn cube(k: &mut Kernel, x: f64, width: f64) -> Brep {
    create_box(k, Vec3::new(x, 0., 0.), width, 3., 4.).unwrap()
}

fn observe(k: &Kernel, result: Option<Brep>, data: &mut Vec<f64>) {
    let Some(mut body) = result else {
        data.extend([0.; 7]);
        return;
    };
    let mut limits = (f64::INFINITY, f64::NEG_INFINITY);
    for &id in body.vertex_list() {
        let x = body.vertex(id).unwrap().point.x;
        limits = (limits.0.min(x), limits.1.max(x));
    }
    let volume = brep_volume_default(k, &mut body, 1e-7).unwrap();
    data.extend([1., volume, limits.0, limits.1, body.face_list().len() as f64,
        body.edge_list().len() as f64, body.vertex_list().len() as f64]);
}
