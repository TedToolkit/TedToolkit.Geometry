// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises issue_746_slit_loops.rs and topology/brep/p3.rs::remove_slit_loops_where_solids_touch.

use solidcore::{Brep, Kernel, Result, Vec3, boolean::api_brep::boolean,
    geom::a_object::BooleanOperation, mass::integrator::properties::{brep_area, brep_volume_default},
    primitive::api_primitives::{create_box, create_cylinder},
    topology::{brep::{p1, p2::ArenaNotifyState, p3::remove_slit_loops_where_solids_touch}, face::p2 as faces}};
use solidcore_record::brep as record;

fn main() -> Result<()> {
    for (name, center, cases) in [
        ("right", Vec3::new(12.5, 5., 2.), true), ("left", Vec3::new(-2.5, 5., 2.), false),
        ("side", Vec3::new(5., 12.5, 2.), false), ("gap", Vec3::new(12.51, 5., 2.), false),
    ] {
        for (label, op, reverse) in [
            ("union", BooleanOperation::Union, false), ("reverse", BooleanOperation::Union, true),
            ("intersection", BooleanOperation::Intersection, false), ("box-difference", BooleanOperation::Difference, false),
            ("post-difference", BooleanOperation::Difference, true),
        ] {
            if !cases && label != "union" { continue; }
            let mut k = Kernel::default();
            let cube = create_box(&mut k, Vec3::ZERO, 10., 10., 10.)?;
            let post = create_cylinder(&mut k, center, 2.5, 6.)?;
            let (a, b) = if reverse { (post, cube) } else { (cube, post) };
            let mut result = boolean(&mut k, a, b, op)?.result;
            let mut row = describe(&result)?;
            let empty = row[2] == 0.;
            row.push(if empty { 0. } else { brep_area(&k, &mut result, 1e-8)? });
            row.push(if empty { 0. } else { brep_volume_default(&k, &mut result, 1e-8)? });
            emit(&format!("{name}-{label}"), row);
        }
    }
    for name in ["single", "chain", "isolated", "partial"] {
        let mut k = Kernel::default();
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut k, &sheet_fixture(name), true)
            .expect("the authored contact loop imports");
        let mut state = ArenaNotifyState::new(&body);
        body.set_editing_enabled(true);
        let removed = remove_slit_loops_where_solids_touch(&mut k, &mut body, &mut state.env(None))?;
        let mut row = describe(&body)?;
        row.push(f64::from(removed));
        row.push(faces::loops(&body, order.faces[0], false, None)?.len() as f64);
        row.push(order.edges.iter().map(|&id| body.edge(id).unwrap().edgeuses.len() / 2).sum::<usize>() as f64);
        emit(&format!("direct-{name}"), row);
    }
    Ok(())
}

fn describe(b: &Brep) -> Result<Vec<f64>> {
    let regions = p1::regions(b, None)?;
    let mut solids = 0;
    let mut voids = 0;
    for &id in &regions {
        if Some(id) == b.infinite_region() { continue; }
        if b.region(id)?.is_void() != 0 { voids += 1; } else { solids += 1; }
    }
    let faces = p1::faces(b, None)?;
    let mut max_loops = 0;
    for &face in &faces {
        max_loops = max_loops.max(faces::loops(b, face, false, None)?.len());
    }
    Ok([regions.len(), b.shells().len(), faces.len(), p1::edges(b, None)?.len(), p1::vertices(b, None)?.len(),
        max_loops, solids, voids].into_iter().map(|x| x as f64).collect())
}

fn sheet_fixture(name: &str) -> record::Brep {
    use record::{Curve, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace, Region, Shell, Surface, Vertex, VERSION};
    let points = [[0.,0.,0.], [4.,0.,0.], [4.,4.,0.], [0.,4.,0.], [1.,1.,0.], [2.,1.,0.], [3.,1.,0.], [3.,1.,2.], [1.,1.,2.]];
    let mut links: Vec<[usize; 2]> = vec![[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,8],[8,4]];
    let (slit, wall): (Vec<usize>, Vec<usize>) = match name {
        "single" => (vec![4], (4..9).collect()),
        "chain" => (vec![4,5], (4..9).collect()),
        "isolated" => { links.insert(4, [4,5]); (vec![4], (5..10).collect()) },
        _ => { links.insert(5, [5,6]); (vec![4,5], vec![4,6,7,8,9]) },
    };
    let mut edges: Vec<_> = links.iter().map(|&[a, b]| Edge { curve: Curve::Line { start: points[a], end: points[b] },
        nurbs: None, interval: [0., 1.], vertices: [a as u32, b as u32], tolerance: 1e-5, uses: vec![] }).collect();
    let loops = [vec![(0, true),(1, true),(2, true),(3, true)], slit.iter().map(|&id| (id, true))
        .chain(slit.iter().rev().map(|&id| (id, false))).collect(), wall.into_iter().map(|id| (id, true)).collect()];
    let mut uses = |slot: usize, face: u32, loop_id: u32| {
        Loop::Edges { edges: loops[slot].iter().enumerate().map(|(i, &(id, forward))| {
            let [a, b] = links[id].map(|index| points[index]);
            let uv = |p: [f64; 3]| if face == 0 { [p[0], p[1]] } else { [p[0] - 1., p[2]] };
            edges[id].uses.push(EdgeUseRef { face, r#loop: loop_id, position: i as u32, upper: !forward });
            OrientedEdge { edge: id as u32, forward, pcurve: Curve2::Spline { knots: vec![0.,0.,1.,1.], points: vec![uv(a), uv(b)] } }
        }).collect() }
    };
    let base = Face { surface: Surface::Plane { origin: [0.;3], u_axis: [1.,0.,0.], v_axis: [0.,1.,0.] }, nurbs: None,
        domain: [[0.,4.],[0.,4.]], loops: vec![uses(0, 0, 0), uses(1, 0, 1)] };
    let wall = Face { surface: Surface::Plane { origin: [1.,1.,0.], u_axis: [1.,0.,0.], v_axis: [0.,0.,1.] }, nurbs: None,
        domain: [[0.,2.],[0.,2.]], loops: vec![uses(2, 1, 0)] };
    record::Brep { version: VERSION, tolerance: 1e-5, regions: vec![Region { shells: vec![0], void: false }],
        shells: vec![Shell::Faces { faces: vec![OrientedFace { face: 0, forward: true }, OrientedFace { face: 1, forward: true }], wires: vec![] }],
        faces: vec![base, wall], edges, vertices: points.into_iter().map(|point| Vertex { point, tolerance: 1e-5 }).collect() }
}

fn emit(name: &str, row: Vec<f64>) {
    print!("{name}");
    for value in row { print!("\t{value}"); }
    println!();
}
