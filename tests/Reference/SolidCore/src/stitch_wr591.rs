// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts wr591_touching_loops_sweep_any_order.rs.

use solidcore::{
    Kernel, Result, Vec3,
    curve::curve::Curve,
    geom::attribute::{AttributeStore, ObjectKey},
    mass::integrator::properties::{PropertyAttributes, brep_area, brep_volume},
    primitive::api_curves::create_line_segment,
    sweep::api_brep::create_linear_sweep,
    topology::{brep::p2::is_manifold_solid, edge},
};

pub(super) fn capture(k: &mut Kernel) -> Result<()> {
    let outline = [Vec3::ZERO, Vec3::new(10., 0., 0.), Vec3::new(10., 6., 0.),
        Vec3::new(0., 6., 0.), Vec3::new(0., 3., 0.)];
    let hole = [Vec3::new(0., 3., 0.), Vec3::new(2., 3.5, 0.), Vec3::new(2., 2.5, 0.)];
    let store = AttributeStore::default();
    let attributes = PropertyAttributes { store: &store, key_of: &|_| ObjectKey(0) };
    for variant in 0..3 {
        let mut curves = polygon(&outline, variant == 1)?;
        curves.extend(polygon(&hole, variant == 2)?);
        for turn in 0..curves.len() {
            let profile: Vec<_> = curves.iter().cycle().skip(turn).take(curves.len()).map(Some).collect();
            let mut b = create_linear_sweep(k, &profile, Vec3::Z, 2., true)?;
            b.refresh_cached_topology();
            let mut manifold_edges = 0;
            for &id in b.edge_list() {
                if edge::is_manifold(&b, id)? {
                    manifold_edges += 1;
                }
            }
            let mut one_loop_faces = 0;
            for &id in b.face_list() {
                if solidcore::topology::face::p2::loops(&b, id, false, None)?.len() == 1 {
                    one_loop_faces += 1;
                }
            }
            let solid = u8::from(is_manifold_solid(&b)?);
            let area = brep_area(k, &mut b, 1e-6)?;
            let volume = brep_volume(k, &mut b, 1e-6, &attributes)?;
            println!("wr591-{variant}-{turn}\t{}\t{}\t{}\t{manifold_edges}\t{one_loop_faces}\t{solid}\t{area:.17e}\t{volume:.17e}",
                b.vertex_list().len(), b.edge_list().len(), b.face_list().len());
        }
    }
    Ok(())
}

fn polygon(points: &[Vec3], reverse: bool) -> Result<Vec<Curve>> {
    (0..points.len()).map(|i| {
        let a = points[i];
        let b = points[(i + 1) % points.len()];
        let (start, end) = if reverse { (b, a) } else { (a, b) };
        Ok(Curve::from(create_line_segment(start, end)?))
    }).collect()
}
