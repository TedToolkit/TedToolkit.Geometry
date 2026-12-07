// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{
    Kernel, Point3,
    blend::fillet_executive::api::fillet_edges,
    boolean::api_brep::boolean_union,
    mass::integrator::properties::brep_volume_default,
    primitive::api_primitives::create_box,
    topology::{
        brep::{p1::faces, validation::{CheckLevel, check_brep}},
        edge, vertex,
    },
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    std::thread::Builder::new()
        .stack_size(32 * 1024 * 1024)
        .spawn(|| run().map_err(|error| error.to_string()))?
        .join()
        .map_err(|_| "the rounded slab reference panicked")??;
    Ok(())
}

fn run() -> solidcore::Result<()> {
    let p = Point3::new;
    // tests/boolean_api.rs::a_slab_a_hair_past_a_fillets_tangent_line_joins_valid
    for (case, offset) in [("near", 1e-5), ("middle", 2e-5), ("upper", 2.5e-5), ("away", 1e-4)] {
        for swapped in [false, true] {
            let mut k = Kernel::default();
            let mut block = create_box(&mut k, p(0.0, 0.0, 0.0), 10.0, 10.0, 10.0)?;
            let corner = block.edges().ids().find(|&id| {
                let Ok((Some(a), Some(b))) = edge::start_end_vertices(&block, id) else { return false; };
                let (a, b) = (vertex::point(&block, a).unwrap(), vertex::point(&block, b).unwrap());
                a.x.abs() + a.y.abs() + b.x.abs() + b.y.abs() < 1e-9
            }).unwrap();
            fillet_edges(&mut k, &mut block, &[corner], 2.0, 1, 1, 1.0)?;
            let slab = create_box(&mut k, p(2.0 + offset, -5.0, 0.0), 6.0, 10.0, 5.0)?;
            let (a, b) = if swapped { (slab, block) } else { (block, slab) };
            let mut result = boolean_union(&mut k, a, b)?;
            let volume = brep_volume_default(&mut k, &mut result, 1e-7)?;
            let valid = check_brep(&mut k, &mut result, CheckLevel::Level2)?.is_valid();
            let key = if swapped { format!("{case}-swapped") } else { case.to_owned() };
            print!("{key}\t{}\t{}\t{}\t{volume:.17e}\t{}", faces(&result, None)?.len(),
                result.vertices().ids().count(), result.edges().ids().count(), u8::from(valid));
            let mut stations = Vec::new();
            for id in result.vertices().ids() {
                let pt = vertex::point(&result, id)?;
                if (pt.x - 2.0).abs() < 1e-3 && pt.y.abs() < 1e-3 {
                    stations.push(pt);
                }
            }
            stations.sort_by(|a,b| a.z.total_cmp(&b.z).then(a.x.total_cmp(&b.x)));
            for station in stations {
                print!("\t{:.17e}\t{:.17e}\t{:.17e}", station.x, station.y, station.z);
            }
            println!();
        }
    }
    Ok(())
}
