// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Brep, Kernel, Result, Vec3};
use solidcore::blend::carried_face::{carried_faces, past_edge_outline, slab_outline};
use solidcore::curve::curve::Curve;
use solidcore::geom::extent3d::Extent3d;
use solidcore::primitive::{api_curves::create_line_segment, api_primitives::{create_box, create_cylinder}};
use solidcore::query::{api_queries::edge_closest_point, poly::PolyBrep};
use solidcore::sweep::api_brep::create_taper_extrude;
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::topology::brep_cache::{BrepCache, CacheObject, CacheSource, arena_identity, make_brep_cache};

fn main() -> Result<()> {
    for (name, start, end, need, reach) in [
        ("square", 0., 0., 6., 500.), ("parallel", 0.5, 0.5, 6., 500.),
        ("lean-positive", 0., 0.25, 6., 500.), ("lean-negative", 0., -0.25, 6., 500.),
        ("lean-start", 0.25, 0., 6., 500.), ("short", 0., 0.25, 6., 20.),
        ("no-room", 0., 0.25, 40., 500.),
    ] {
        let outline = slab_outline(10., start, end, need, reach)?;
        row(name, outline.into_iter().flatten().flatten());
        if name == "lean-positive" {
            for (label, side, width) in [("past-positive", 1., 8.), ("past-negative", -1., 8.), ("past-capped", -1., 30.)] {
                row(label, past_edge_outline(10., [start, end], &outline.unwrap(), side, width)?.into_iter().flatten());
            }
        }
    }
    let mut k = Kernel::default();
    let mut prism = l_prism(&mut k, 0.)?;
    observe_support(&k, &mut prism, "inner", Vec3::new(20., 20., 5.))?;
    observe_support(&k, &mut prism, "convex", Vec3::new(40., 0., 5.))?;
    observe_support(&k, &mut prism, "rim", Vec3::new(30., 20., 10.))?;
    transform_matrix(&mut k, &mut prism, &[
        [1., 0., 0.25, 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.],
    ], false)?;
    observe_support(&k, &mut prism, "leaning-prism", Vec3::new(20., 20., 10.))?;
    let mut tapered = l_prism(&mut k, 0.1)?;
    let mut count = 0;
    for id in tapered.edge_list().to_vec() { count += carried_faces(&k, &mut tapered, id, 6.)?.len(); }
    row("tapered", [count as f64]);

    let mut cuboid = create_box(&mut k, Vec3::ZERO, 4., 3., 2.)?;
    let mut cylinder = create_cylinder(&mut k, Vec3::ZERO, 2., 4.)?;
    identify_bounds_owners(&mut cuboid)?;
    identify_bounds_owners(&mut cylinder)?;
    let box_index = make_brep_cache(&k, CacheSource::Brep(&cuboid), &arena_identity)?;
    let cylinder_index = make_brep_cache(&k, CacheSource::Brep(&cylinder), &arena_identity)?;
    for (name, cache, limits) in [
        ("box-all", &box_index, [-1., -1., -1., 5., 4., 3.]),
        ("box-corner", &box_index, [-0.1, -0.1, -0.1, 0.1, 0.1, 0.1]),
        ("box-face", &box_index, [1., 1., -0.1, 2., 2., 0.1]),
        ("box-empty", &box_index, [1., 1., 0.8, 2., 2., 1.2]),
        ("cylinder-all", &cylinder_index, [-3., -3., -1., 3., 3., 5.]),
        ("cylinder-wall", &cylinder_index, [-2.1, -0.1, 1., -1.9, 0.1, 3.]),
    ] {
        observe_index(name, cache, limits)?;
    }
    let mut poly = PolyBrep::new(&k, 1e-5);
    let region = poly.add_region()?;
    let shell = poly.add_shell(region)?;
    let face = poly.add_face(&k, shell, 0.03, None)?;
    let points = [Vec3::ZERO, Vec3::new(2., 0., 0.), Vec3::new(2., 1., 0.), Vec3::new(0., 1., 0.)];
    let ring = poly.start_poly_edge_loop(face)?;
    for (i, &p) in points.iter().enumerate() {
        let vertex = poly.add_vertex(&k, p, if i == 0 { 0.02 } else { 0. })?;
        poly.add_poly_edge(&k, ring, 0.01, p, points[(i + 1) % 4], vertex)?;
    }
    poly.finish_poly_edge_loop(ring)?;
    let index = make_brep_cache(&k, CacheSource::PolyBrep(&poly), &arena_identity)?;
    for (name, limits) in [
        ("polygon-all", [-1., -1., -1., 3., 2., 1.]), ("polygon-edge-zone", [0.5, -0.005, 0., 1.5, -0.004, 0.]),
        ("polygon-face-zone", [0.5, 0.4, 0.02, 1.5, 0.6, 0.025]),
        ("polygon-vertex-zone", [-0.016, -0.016, -0.016, -0.012, -0.012, -0.012]),
        ("polygon-empty", [0.5, 0.4, 0.2, 1.5, 0.6, 0.3]),
    ] { observe_index(name, &index, limits)?; }
    Ok(())
}

fn l_prism(k: &mut Kernel, draft: f64) -> Result<Brep> {
    let points = [(0., 0.), (40., 0.), (40., 20.), (20., 20.), (20., 40.), (0., 40.)];
    let mut curves = Vec::new();
    for (i, &(x, y)) in points.iter().enumerate() {
        let (a, b) = points[(i + 1) % points.len()];
        curves.push(Curve::from(create_line_segment(Vec3::new(x, y, 0.), Vec3::new(a, b, 0.))?));
    }
    let refs = curves.iter().map(Some).collect::<Vec<_>>();
    create_taper_extrude(k, &refs, 10., draft, 3, false)
}

fn observe_support(k: &Kernel, prism: &mut Brep, name: &str, sample: Vec3) -> Result<()> {
    let id = prism.edge_list().iter().copied().find(|&e| edge_closest_point(k, prism, e, sample)
        .is_ok_and(|hit| hit.closest.distance < 1e-8)).unwrap();
    let faces = carried_faces(k, prism, id, 6.)?;
    let mut values = vec![faces.len() as f64];
    let mut measurements = faces.iter().map(|f| (f.along.cross(f.across), f)).collect::<Vec<_>>();
    measurements.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
    for (normal, f) in measurements {
        let direction = f.across * f.other_side;
        values.extend([normal.x, normal.y, normal.z, direction.x, direction.y, direction.z, f.length, f.reach,
            f.ends[0], f.ends[1], f.depth[0], f.depth[1]]);
    }
    row(name, values);
    Ok(())
}

fn observe_index(name: &str, cache: &BrepCache, [x, y, z, a, b, c]: [f64; 6]) -> Result<()> {
    let window = Extent3d::from_bounds(x, y, z, a, b, c);
    let mut counts = Vec::new();
    for tree in [cache.vertex_tree(), cache.curve_tree(), cache.surface_tree()] {
        counts.push(tree.unwrap().objects_in_box(&window)?.len() as f64);
    }
    row(name, counts);
    Ok(())
}

fn identify_bounds_owners(body: &mut Brep) -> Result<()> {
    // The reference cache identifies owners through its supplied key adapter.
    for id in body.edge_list().to_vec() {
        body.edge_mut(id)?.curve.as_mut().unwrap().set_owner(Some(arena_identity(CacheObject::Edge(id))), None);
    }
    for id in body.face_list().to_vec() {
        body.face_mut(id)?.surface.as_mut().unwrap().set_owner(Some(arena_identity(CacheObject::Face(id))));
    }
    Ok(())
}

fn row(name: &str, values: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in values { print!("\t{value:.17}"); }
    println!();
}
