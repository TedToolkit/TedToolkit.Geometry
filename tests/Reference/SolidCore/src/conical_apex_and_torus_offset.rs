// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes offset truncation at an apex and signed minor radius changes of a ring torus.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};

use solidcore::{Kernel, Vec3, kernel::UpstreamFixes, primitive::api_primitives::create_cone, topology::face::p1::swap_uv};
use solidcore_ops::{Body, make_sphere, make_torus, offset_surface, session, stitch::open_edges};

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut kernel = Kernel::default();
    for (name, base, top, swapped) in [
        ("apex-start", 1., 2., false), ("apex-end", 2., 1., false), ("apex-swapped", 1., 2., true),
    ] {
        let center = Vec3::new(2., -3., 4.);
        let body = Body::from_kernel(create_cone(&mut kernel, center, base, top, 3.)?);
        let (_, order) = body.to_record()?;
        let r = (base + top) * 0.5 * FRAC_1_SQRT_2;
        let point = [center.x + r, center.y + r, center.z + 1.5];
        let wall = body.face_at(&order, point, 1e-6)?.ok_or("missing source frustum")?;
        if swapped {
            swap_uv(&kernel, &mut body.kernel(), order.faces[wall])?;
        }
        let (_, order) = body.to_record()?;
        let wall = body.face_at(&order, point, 1e-6)?.ok_or("missing offset selection")?;
        let distance = if swapped { 1.2 } else { -1.2 };
        measure(name, offset_surface(&body, &order, &[wall], distance, 0.001)?, &kernel)?;
    }

    for (name, distance, swapped) in [
        ("torus-expand", 0.75, false), ("torus-contract", -1., false), ("torus-swapped", 0.75, true),
    ] {
        let body = make_torus([2., -3., 4.], 8., 2.)?;
        let (_, order) = body.to_record()?;
        if swapped {
            swap_uv(&kernel, &mut body.kernel(), order.faces[0])?;
        }
        let (_, order) = body.to_record()?;
        measure(name, offset_surface(&body, &order, &[0], distance, 0.001)?, &kernel)?;
    }
    let ring = make_torus([2., -3., 4.], 8., 2.)?;
    let (_, order) = ring.to_record()?;
    emit("torus-collapse", [f64::from(offset_surface(&ring, &order, &[0], -2.5, 0.001).is_err())]);
    let sphere = make_sphere([2., -3., 4.], 5.)?;
    let (_, order) = sphere.to_record()?;
    swap_uv(&kernel, &mut sphere.kernel(), order.faces[0])?;
    let (_, order) = sphere.to_record()?;
    measure("sphere-swapped", offset_surface(&sphere, &order, &[0], 1., 0.001)?, &kernel)?;
    Ok(())
}

pub(super) fn measure(name: &str, (body, closed): (Body, bool), kernel: &Kernel) -> Result<(), Box<dyn Error>> {
    let (_, order) = body.to_record()?;
    let (lo, hi) = body.bounds()?;
    let area = body.area(1e-8)?;
    let volume = if closed { body.volume(1e-8)? } else { 0. };
    let open = open_edges(&body)?.len();
    let b = body.kernel();
    let face = b.face(order.faces[0])?;
    let support = face.surface.as_ref().ok_or("missing offset support")?;
    let chart = face.uv_domain;
    let mut row = vec![order.faces.len() as f64, order.edges.len() as f64, open as f64, f64::from(closed), area, volume,
        lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]];
    for (u, v) in [(0.31, 0.67), (0., 0.), (1., 1.)] {
        let p = support.evaluate_point(kernel, chart.evaluate(u, v))?;
        row.extend([p.x, p.y, p.z]);
    }
    emit(name, row);
    Ok(())
}

pub(super) fn emit(name: &str, row: impl IntoIterator<Item = f64>) {
    print!("{name}");
    for value in row { print!("\t{value:.17e}"); }
    println!();
}
