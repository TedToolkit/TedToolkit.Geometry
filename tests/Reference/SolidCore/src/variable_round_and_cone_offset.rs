// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes checked variable fillets and the retained-domain branch of exact cone offsets.

use std::{error::Error, f64::consts::FRAC_1_SQRT_2};
use solidcore::{Kernel, Vec3, curve::curve::Curve, kernel::UpstreamFixes,
    primitive::{api_curves::create_line_segment, api_primitives::create_cone},
    sweep::api_brep::create_taper_extrude, topology::face::p1::swap_uv};
use solidcore_ops::{Body, Error as OpsError, Order, fillet_variable_ordered, make_box, offset_surface, session, stitch::open_edges};

const KNOTS: [f64; 4] = [0., 0., 1., 1.];

pub fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|error| error.to_string()))?.join().map_err(|_| "the reference worker panicked")??;
    Ok(())
}

fn observe() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel::default();
    let wedge = wedge(&mut k)?;
    let (_, order) = wedge.to_record()?;
    let edge = edge_at(&wedge, &order, [20., 0., 15.])?;
    let before = wedge.volume(1e-8)?;
    let Err(OpsError::RoomRunsOut { at, largest }) =
        fillet_variable_ordered(&wedge, &order, edge, [0., 0., 15.], 1, &KNOTS, &[12., 12.])
        else { return Err("missing variable-band refusal".into()); };
    emit("law-refusal", [at, largest, before, wedge.volume(1e-8)?]);
    fillet_variable_ordered(&wedge, &order, edge, [0., 0., 15.], 1, &KNOTS, &[9., 0.])?;
    round("law-wedge", wedge)?;

    for (key, x) in [("law-forward", -0.1), ("law-reverse", 30.1)] {
        let box_body = make_box([0.; 3], [30., 20., 10.])?;
        let (_, order) = box_body.to_record()?;
        let edge = edge_at(&box_body, &order, [15., 0., 10.])?;
        fillet_variable_ordered(&box_body, &order, edge, [x, 0., 10.], 1, &KNOTS, &[1.5, 3.])?;
        round(key, box_body)?;
    }

    for (key, base, top, distance, swapped) in [
        ("cone-flaring", 3., 6., 1.5, false), ("cone-narrowing", 6., 3., -1.25, false),
        ("cone-swapped", 3., 6., 1.5, true),
    ] {
        let (source, order, wall) = cone(&mut k, base, top, swapped)?;
        let (shell, closed) = offset_surface(&source, &order, &[wall], distance, 0.001)?;
        let (_, order) = shell.to_record()?;
        let (lo, hi) = shell.bounds()?;
        emit(key, [order.faces.len() as f64, order.edges.len() as f64, open_edges(&shell)?.len() as f64, f64::from(closed),
            shell.area(1e-8)?, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]]);
    }
    let (source, order, wall) = cone(&mut k, 3., 6., false)?;
    emit("cone-collapse", [f64::from(offset_surface(&source, &order, &[wall], -20., 0.001).is_err())]);
    Ok(())
}

fn cone(k: &mut Kernel, base: f64, top: f64, swapped: bool) -> Result<(Body, Order, usize), Box<dyn Error>> {
    let body = Body::from_kernel(create_cone(k, Vec3::new(2., -3., 4.), base, top, 8.)?);
    let (_, order) = body.to_record()?;
    let middle = (base + top) * 0.5 * FRAC_1_SQRT_2;
    let on_wall = [2. + middle, -3. + middle, 8.];
    let wall = body.face_at(&order, on_wall, 1e-6)?.ok_or("missing conical wall")?;
    if swapped {
        swap_uv(k, &mut body.kernel(), order.faces[wall])?;
        let (_, order) = body.to_record()?;
        let wall = body.face_at(&order, on_wall, 1e-6)?.ok_or("missing swapped wall")?;
        return Ok((body, order, wall));
    }
    Ok((body, order, wall))
}

fn wedge(k: &mut Kernel) -> solidcore::Result<Body> {
    let points = [Vec3::ZERO, Vec3::new(40., 0., 0.), Vec3::new(0., 20., 0.)];
    let curves: Vec<Curve> = (0..points.len()).map(|i| create_line_segment(points[i], points[(i + 1) % points.len()])
        .map(Curve::from)).collect::<solidcore::Result<_>>()?;
    let refs: Vec<_> = curves.iter().map(Some).collect();
    create_taper_extrude(k, &refs, 15., 0., 3, false).map(Body::from_kernel)
}

fn edge_at(body: &Body, order: &Order, point: [f64; 3]) -> Result<usize, Box<dyn Error>> {
    for edge in 0..order.edges.len() {
        let observed = body.edge_middle(order, edge)?;
        if observed.iter().zip(point).all(|(a, b)| (a - b).abs() < 1e-8) { return Ok(edge); }
    }
    Err("missing variable round edge".into())
}

fn round(key: &str, body: Body) -> Result<(), Box<dyn Error>> {
    let (_, order) = body.to_record()?;
    emit(key, [order.faces.len() as f64, order.edges.len() as f64, open_edges(&body)?.len() as f64, body.area(1e-8)?, body.volume(1e-8)?]);
    Ok(())
}

fn emit(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
