// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the collapsed and short spline span regressions in solidcore-ops/tests/heal.rs.

use solidcore::Kernel;
use solidcore::curve::curve::CurveKind;
use solidcore::eval::pcurve;
use solidcore::heal::tolerance_defects::{Healed, Refusal, cut_degenerate_pieces};
use solidcore::kernel::UpstreamFixes;
use solidcore::topology::{brep::p3::edit_brep, edge};
use solidcore_ops::{Body, heal, make_box, session};
use solidcore_record::brep::{Brep, Curve, Curve2, Loop};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(UpstreamFixes::NAMES.iter().copied())?;
    let clean = make_box([0.; 3], [10.; 3])?;
    let (base, clean_order) = clean.to_record()?;
    let (result, report) = heal::heal_tolerance_defects(&clean, &clean_order)?;
    println!("clean\t{}\t{}\t{}", u8::from(result.is_some()), u8::from(report.before.is_some()), report.cut_pieces);

    for case in ["repair", "movement", "partial", "endpoint", "support", "weighted", "varying-weights"] {
        let mut record = base.clone();
        let tolerance = match case { "movement" => 1e-8, "partial" => 4.5e-7, _ => 1e-3 };
        let index = add_span(&mut record, case)?;
        if case == "repair" {
            let (body, order) = Body::from_record(&record, true)?;
            let (result, report) = heal::heal_tolerance_defects(&body, &order)?;
            println!("ops\t{}\t{}\t{}\t{}\t{}", u8::from(result.is_some()), report.cut_pieces,
                u8::from(report.before.as_ref().is_some_and(|before| before.is_valid())),
                u8::from(report.after.as_ref().is_some_and(|after| after.is_valid())),
                result.map_or(0, |result| result.face_source.len()));
        }
        let mut kernel = Kernel::default();
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true)?;
        let id = order.edges[index];
        let result = edit_brep(&mut kernel, &mut body, |k, b, scope| {
            edge::set_tolerance(b, id, tolerance, false, false)?;
            if case == "endpoint" {
                let start = edge::start_end_vertices(b, id)?.0.expect("edge start");
                b.vertex_mut(start)?.point.z += 0.01;
            }
            let mut healed = Healed::default();
            cut_degenerate_pieces(k, b, scope.env, &mut healed)?;
            Ok(healed)
        })?;
        let (why, refusal_bound) = match result.refused_edges.first().map(|pair| pair.1) {
            None => (0, 0.),
            Some(Refusal::PieceTooLong(bound)) => (1, bound),
            Some(Refusal::CutEnd(bound)) => (2, bound),
            Some(Refusal::CutOffFace(_, bound)) => (3, bound.unwrap_or(-1.)),
            Some(other) => return Err(format!("Unexpected refusal {other:?} in {case}").into()),
        };
        let range = edge::interval(&body, id)?;
        let CurveKind::BSpline(form) = edge::curve(&body, id)?.ok_or("Missing spline")?.kind() else {
            return Err("Expected the retained spline".into());
        };
        let (_, multiplicities) = form.knots(None)?;
        let movement = result.cut_pieces.first().map_or(0., |pair| pair.1);
        println!("{case}\t{}\t{why}\t{movement:.17e}\t{refusal_bound:.17e}\t{:.17e}\t{}",
            result.cut_pieces.len(), range.max() - range.min(), multiplicities.iter().sum::<usize>());
    }
    Ok(())
}

pub(crate) fn add_span(record: &mut Brep, case: &str) -> Result<usize, Box<dyn Error>> {
    record.tolerance = 1e-5;
    for vertex in &mut record.vertices { vertex.tolerance = 1e-3; }
    for edge in &mut record.edges { edge.tolerance = 1e-3; }
    let index = record.edges.iter().position(|edge| {
        let [a, b] = edge.vertices.map(|index| record.vertices[index as usize].point);
        a[1] == 0. && a[2] == 0. && b[1] == 0. && b[2] == 0. && (a[0] - b[0]).abs() == 10.
    }).ok_or("Missing box edge")?;
    let edge = &mut record.edges[index];
    let [a, b] = edge.vertices.map(|index| record.vertices[index as usize].point);
    let dt = if matches!(case, "partial" | "movement") { 1e-8 } else { 1e-9 };
    let (stations, knots) = if case == "partial" {
        let (s, t) = (0.3 + 3. * dt, 0.6 + 3. * dt);
        (vec![0., 0.1, 0.2, 0.3, 0.3 + dt, 0.3 + 2. * dt, s, s + (0.6 - s) / 3., s + 2. * (0.6 - s) / 3.,
            0.6, 0.6 + dt, 0.6 + 2. * dt, t, t + (1. - t) / 3., t + 2. * (1. - t) / 3., 1.],
            vec![0., 0., 0., 0., 0.3, 0.3, 0.3, s, s, s, 0.6, 0.6, 0.6, t, t, t, 1., 1., 1., 1.])
    } else {
        (vec![0., 1. / 6., 2. / 6., 0.5, 0.5 + dt, 0.5 + 2. * dt, 0.5 + 3. * dt, 4. / 6., 5. / 6., 1.],
            vec![0., 0., 0., 0., 1., 1., 1., 2., 2., 2., 3., 3., 3., 3.])
    };
    let mut points: Vec<_> = stations.iter().map(|&t| [a[0] + t * (b[0] - a[0]), 0., 0.]).collect();
    if case == "support" { points[1][2] = 0.01; }
    edge.curve = if matches!(case, "weighted" | "varying-weights") {
        let homogeneous = points.iter().enumerate().map(|(i, &[x, y, z])| {
            let w = if case == "varying-weights" && i == 4 { 1. } else { 2. };
            [w * x, w * y, w * z, w]
        }).collect();
        Curve::RationalSpline { knots: knots.clone(), homogeneous }
    } else {
        Curve::Spline { knots: knots.clone(), points }
    };
    edge.nurbs = None;
    edge.interval = [0., *knots.last().ok_or("Missing knots")?];
    for occurrence in edge.uses.clone() {
        let Loop::Edges { edges } = &mut record.faces[occurrence.face as usize].loops[occurrence.r#loop as usize] else {
            return Err("Missing trim".into());
        };
        let trim = &mut edges[occurrence.position as usize].pcurve;
        let [low, high] = trim.interval().ok_or("Missing UV interval")?;
        let eval = solidcore_convert::curve2(trim);
        let a = pcurve::eval(&eval, low).ok_or("Missing UV start")?;
        let b = pcurve::eval(&eval, high).ok_or("Missing UV end")?;
        *trim = Curve2::Spline { knots: knots.clone(), points: stations.iter()
            .map(|&t| [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]).collect() };
    }
    Ok(index)
}
