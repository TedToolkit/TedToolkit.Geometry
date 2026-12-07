// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Captures signed first and second moments from mass/enclosure.rs.

use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::enclosure::{EnclosureStop, Quantity, enclose_quantity, moment_centre};
use solidcore::math::Vec3;
use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
use solidcore::primitive::api_primitives::{create_box, create_cone, create_sphere};
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

fn emit(key: &str, k: &Kernel, body: &mut Brep, powers: [u8; 3], target: f64) -> solidcore::Result<()> {
    let [x, y, z] = powers;
    let centre = moment_centre(k, body)?;
    let bounds = enclose_quantity(k, body, Quantity::Moment { x, y, z }, target)?;
    let stop = match bounds.stop {
        EnclosureStop::Reached => 0,
        EnclosureStop::Floor => 1,
        EnclosureStop::Budget => 2,
        EnclosureStop::Exhausted => 3,
        EnclosureStop::Settled => unreachable!("a width request has no sign stop"),
    };
    println!("{key}\t{target:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{stop}\t{:.17e}",
        centre.x, centre.y, centre.z, bounds.lo, bounds.hi, bounds.least);
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut bx = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    for (suffix, powers) in [
        ("x", [1, 0, 0]), ("y", [0, 1, 0]), ("z", [0, 0, 1]),
        ("xx", [2, 0, 0]), ("yy", [0, 2, 0]), ("zz", [0, 0, 2]),
        ("xy", [1, 1, 0]), ("xz", [1, 0, 1]), ("yz", [0, 1, 1]),
    ] {
        emit(&format!("box-{suffix}"), &k, &mut bx, powers, 1e-7)?;
    }
    let mut translated = create_box(&mut k, Point3::new(4., -5., 7.), 2., 3., 4.)?;
    emit("translated-xx", &k, &mut translated, [2, 0, 0], 1e-7)?;

    let mut rotated = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    transform_matrix(&mut k, &mut rotated, &[
        [0.6, 0.8, 0., 0.], [-0.8, 0.6, 0., 0.], [0., 0., 1., 0.], [1.6, -0.2, 0., 1.],
    ], true)?;
    emit("rotated-xy", &k, &mut rotated, [1, 1, 0], 1e-7)?;
    let uses = rotated.faceuses().ids().collect::<Vec<_>>();
    for id in uses {
        let side = rotated.faceuse_mut(id)?;
        side.orientation = match side.orientation { OrientType::Same => OrientType::Opposite, _ => OrientType::Same };
    }
    emit("reversed-xy", &k, &mut rotated, [1, 1, 0], 1e-7)?;

    let mut frustum = create_cone(&mut k, Point3::ZERO, 2., 1., 2.)?;
    emit("frustum-z", &k, &mut frustum, [0, 0, 1], 0.15)?;
    emit("frustum-xx", &k, &mut frustum, [2, 0, 0], 0.2)?;
    emit("frustum-zz", &k, &mut frustum, [0, 0, 2], 0.15)?;

    let mut sphere = create_sphere(&mut k, Point3::ZERO, 2.)?;
    emit("sphere-zz", &k, &mut sphere, [0, 0, 2], 0.3)?;

    let mut gapped = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    let top = gapped.faces().iter().find(|(_, face)| {
        face.surface.as_ref().is_some_and(|surface| {
            surface.evaluate_point(&k, face.uv_domain.mid()).is_ok_and(|p| p.z == 4.)
        })
    }).expect("top face").0;
    let mut placement = Axis2Placement::default();
    placement.translate(Vec3::Z * 0.02);
    gapped.face_mut(top)?.surface.as_mut().expect("top support").transform(&k, &placement, None)?;
    emit("gap-z", &k, &mut gapped, [0, 0, 1], 0.025)?;
    Ok(())
}
