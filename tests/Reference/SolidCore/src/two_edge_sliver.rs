// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the squeezed-riser regressions from solidcore-ops/tests/heal.rs.

use crate::short_edge_contraction::{contraction_probe, load_fixture};
use solidcore::Kernel;
use solidcore::curve::curve::Curve;
use solidcore::heal::tolerance_defects::{
    Healed, Refusal, collapse_coincident_two_edge_faces, collapse_short_edges, squeeze_targets,
};
use solidcore::math::Vec3;
use solidcore::nurbs::{b_spline_curve::BSplineCurve, crv_basic, math::CPoint};
use solidcore::topology::{brep::{p1, p3::edit_brep}, edge, edgeuse::p1 as eu1, face::p2 as face2,
    loopuse as lu1, vertex};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let record = contraction_probe();
    let mut kernel = Kernel::default();
    for case in ["coincident", "bow-keep", "bow-drop", "larger-keep", "larger-drop"] {
        let (mut body, order) = load_fixture(&mut kernel, &record)?;
        let targets = squeeze_targets(&kernel, &body)?;
        edit_brep(&mut kernel, &mut body, |k, b, scope| {
            collapse_short_edges(k, b, scope.env, &targets, &mut Healed::default())
        })?;

        let face = order.faces[2];
        let loop_id = face2::loops(&body, face, false, None)?[0];
        let loop_use = body.loop_(loop_id)?.loopuse.ok_or("Missing riser loop use")?;
        let uses = lu1::edgeuses(&body, loop_use, None, None)?;
        let keep = eu1::edge(&body, uses[0])?.ok_or("Missing kept edge")?;
        let drop = eu1::edge(&body, uses[1])?.ok_or("Missing removed edge")?;
        let keep_source = order.edges.iter().position(|&edge| edge == keep).ok_or("Missing kept source")?;
        let drop_source = order.edges.iter().position(|&edge| edge == drop).ok_or("Missing removed source")?;
        let healed = edit_brep(&mut kernel, &mut body, |k, b, scope| {
            let side = if case.ends_with("keep") { keep } else { drop };
            if case.starts_with("larger") {
                edge::set_tolerance(b, side, 2e-3, false, false)?;
            }
            if case.starts_with("bow") {
                let (start, end) = edge::start_end_vertices(b, side)?;
                let p = vertex::point(b, start.expect("riser start"))?;
                let q = vertex::point(b, end.expect("riser end"))?;
                let middle = (p + q) * 0.5 + Vec3::new(0., 0., 2.02e-3);
                let poles = [p, middle, q].map(CPoint::from_point).to_vec();
                let spline = crv_basic::Curve::new(poles, 2, vec![0., 0., 0., 1., 1., 1.])?;
                let curve = Curve::from(BSplineCurve::from_nurb(spline, 3, false));
                let range = curve.natural_interval();
                let options = edge::SetCurveOptions { delete_old_curve: true, ..edge::SetCurveOptions::default() };
                edge::set_curve(b, side, Some(curve), options, scope.env, [None, None])?;
                edge::set_interval(b, side, &range)?;
            }
            let mut healed = Healed::default();
            collapse_coincident_two_edge_faces(k, b, scope.env, &mut healed)?;
            Ok(healed)
        })?;
        let (reason, bound) = match (&healed.collapsed[..], &healed.refused_faces[..]) {
            ([(id, bound)], []) if *id == face => (0, *bound),
            ([], [(id, Refusal::NotCoincident(bound))]) if *id == face => (1, *bound),
            ([], [(id, Refusal::WouldGrow)]) if *id == face => (2, 0.),
            other => return Err(format!("Unexpected {case} result {other:?}").into()),
        };
        println!("{case}\t{reason}\t{bound:.17e}\t{keep_source}\t{drop_source}\t{}\t{}\t{}\t{:.17e}",
            p1::faces(&body, None)?.len(), p1::edges(&body, None)?.len(), p1::vertices(&body, None)?.len(),
            edge::tolerance(&body, keep)?);
    }
    Ok(())
}
