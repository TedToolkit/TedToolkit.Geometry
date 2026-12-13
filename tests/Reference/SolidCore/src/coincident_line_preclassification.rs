// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use serde_json::{Value, json};
use solidcore::{
    Brep, Kernel, Point3, SolidError, Vec3,
    boolean::api_brep::{boolean_difference, boolean_union},
    error::{Reason, boolean::BooleanFailure},
    geom::tol::xsect_tol_3d_from_zones,
    mass::integrator::properties::brep_volume_default,
    nurbs::math::gamma,
    primitive::api_primitives::create_box,
    surface::surface::SurfaceKind,
    topology::{
        brep::{p1, validation::{CheckLevel, check_brep}},
        edge,
        face::{self, p3::{FaceBreps, FaceIntersectOptions, face_intersect_breps}},
        proto_topology::p1::api_transform::{TransformObject, api_rotate, api_translate},
        vertex,
    },
};

fn main() -> solidcore::Result<()> {
    run(Kernel::default, false)
}

pub fn run(make_kernel: fn() -> Kernel, report_status: bool) -> solidcore::Result<()> {
    let mut k = make_kernel();
    let zone = 1e-5;
    let tol = xsect_tol_3d_from_zones(&k, zone, zone);
    for (key, length, start_gap, end_gap, reversed) in [
        ("parallel", 4.0, 1.5e-5, 1.5e-5, false),
        ("crossing-reversed", 4.0, -1.5e-5, 1.5e-5, true),
        ("indeterminate-ends", 3e-5, -1e-5, 1e-5, false),
        ("one-end-outside", 4.0, -1.5e-5, 2.5e-5, false),
        ("at-limit", 4.0, -2e-5, 2e-5, false),
    ] {
        let a0 = Point3::new(0.0, 0.0, 0.0);
        let a1 = Point3::new(length, 0.0, 0.0);
        let mut b0 = Point3::new(0.0, start_gap, 0.0);
        let mut b1 = Point3::new(length, end_gap, 0.0);
        if reversed {
            core::mem::swap(&mut b0, &mut b1);
        }
        // Endpoint decision from boolean/topology_intersector/p2.rs::coincident_line_edges.
        let rounded = |p: Point3, q: Point3| p.distance(q) + gamma(8) * (p.length() + q.length());
        let within = |p: Point3, q: Point3| rounded(p, q) < tol;
        let related = rounded(a0, a1) > 2.0 * tol && rounded(b0, b1) > 2.0 * tol
            && ((within(a0, b0) && within(a1, b1)) || (within(a0, b1) && within(a1, b0)));
        println!("{key}\t{}", u8::from(related));
    }

    let mut bx = tilted_cube(&mut k)?;
    let mut planes = 0;
    for id in p1::faces(&bx, None)? {
        if face::p2::surface(&bx, id)?.is_some_and(|support| matches!(support.kind(), SurfaceKind::Plane(_))) {
            planes += 1;
        }
    }
    let edges = p1::edges(&bx, None)?.len();
    let vertices = p1::vertices(&bx, None)?.len();
    let valid = check_brep(&mut k, &mut bx, CheckLevel::Level2)?.is_valid();
    let volume = brep_volume_default(&k, &mut bx, 1e-9)?;
    println!("rotated-box\t{planes}\t{edges}\t{vertices}\t{}\t{volume:.17e}", u8::from(valid));

    let mut left = create_box(&mut k, Point3::new(-2.0, 16.0, 0.0), 4.0, 4.0, 4.0)?;
    let selected_left = p1::faces(&left, None)?;
    let selected_right = p1::faces(&bx, None)?;
    for (cap, a, b) in [("bottom", selected_left[0], selected_right[0]), ("top", selected_left[1], selected_right[1])] {
        let hit = face_intersect_breps(&k, FaceBreps::Two(&mut left, &mut bx), a, b, zone, 20.0,
            &FaceIntersectOptions::default())?;
        let mut lengths = Vec::new();
        for run in hit.curves_3d {
            let i = run.natural_interval();
            lengths.push(run.evaluate_point(&k, i.min())?.distance(run.evaluate_point(&k, i.max())?));
        }
        lengths.sort_by(f64::total_cmp);
        let [first, second] = lengths.as_slice() else { panic!("expected two cap runs"); };
        println!("wr619-cap-{cap}\t{first:.17e}\t{second:.17e}");
    }
    let mut joined = report_union("wr619-union", boolean_union(&mut k, left, bx), report_status)?;
    let valid = check_brep(&mut k, &mut joined, CheckLevel::Level2)?.is_valid();
    let volume = brep_volume_default(&k, &mut joined, 1e-9)?;
    let regions = p1::regions(&joined, None)?.into_iter().filter(|r| Some(*r) != joined.infinite_region()).count();
    let faces = p1::faces(&joined, None)?.len();
    let vertices = p1::vertices(&joined, None)?.len();
    let edges = p1::edges(&joined, None)?.len();
    println!("wr619-union\t{}\t{volume:.17e}\t{regions}\t{faces}\t{vertices}\t{edges}", u8::from(valid));
    let mut stations = Vec::new();
    let mut outer = Vec::new();
    for id in p1::edges(&joined, None)? {
        let edge = joined.edge(id)?;
        let Some(curve) = edge.curve.as_ref() else { continue };
        let a = curve.evaluate_point(&k, edge.interval.min())?;
        let b = curve.evaluate_point(&k, edge.interval.max())?;
        if [a, b].into_iter().all(|p| (p.x - 2.0).abs() < 1e-4 && (p.y - 20.0).abs() < 1e-4)
            && (a.z - b.z).abs() > 3.0
        {
            outer.push(if a.z < b.z { (a, b) } else { (b, a) });
        }
        if [a, b].into_iter().all(|p| (p.x - (2.0 - 20.0 * 1.5e-5)).abs() < 1e-4 && (p.y - 20.0).abs() < 1e-4)
            && (a.z - b.z).abs() > 3.0
        {
            stations.push(if a.z < b.z { (a, b) } else { (b, a) });
        }
    }
    let [(low, high)] = stations.as_slice() else { panic!("expected one vertical contact edge"); };
    println!("wr619-vertical\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        low.x, low.y, low.z, high.x, high.y, high.z);
    let [(low, high)] = outer.as_slice() else { panic!("expected one outer vertical edge"); };
    println!("wr619-vertical-outer\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        low.x, low.y, low.z, high.x, high.y, high.z);

    let left = create_box(&mut k, Point3::new(-2.0, 16.0, 0.0), 4.0, 4.0, 4.0)?;
    let right = tilted_cube(&mut k)?;
    let swapped = report_union("wr619-union-swapped", boolean_union(&mut k, right, left), report_status);
    match swapped {
        Ok(mut swapped) => {
            let valid = check_brep(&mut k, &mut swapped, CheckLevel::Level2)?.is_valid();
            let volume = brep_volume_default(&k, &mut swapped, 1e-9)?;
            println!("wr619-union-swapped\t{}\t{volume:.17e}", u8::from(valid));
        }
        Err(error) if !report_status => return Err(error),
        Err(_) => {}
    }

    // The material retention guard leaves an ordinary joined bar intact.
    let base = create_box(&mut k, Point3::ZERO, 4.0, 4.0, 4.0)?;
    let bar = create_box(&mut k, Point3::new(2.0, 1.0, 1.0), 4.0, 2.0, 2.0)?;
    let mut ordinary = report_union("wr619-ordinary", boolean_union(&mut k, base, bar), report_status)?;
    let solids = p1::regions(&ordinary, None)?.into_iter().filter(|r| Some(*r) != ordinary.infinite_region()).count();
    let faces = p1::faces(&ordinary, None)?.len();
    let edges = p1::edges(&ordinary, None)?.len();
    let volume = brep_volume_default(&k, &mut ordinary, 1e-9)?;
    println!("wr619-ordinary\t{solids}\t{faces}\t{edges}\t{volume:.17e}");

    let mut left = create_box(&mut k, Point3::new(-2.0, 16.0, 0.0), 4.0, 4.0, 4.0)?;
    let mut right = tilted_cube(&mut k)?;
    for body in [&mut left, &mut right] {
        for id in p1::edges(body, None)? {
            edge::set_tolerance(body, id, 0.0, false, false)?;
        }
        for id in p1::vertices(body, None)? {
            vertex::set_tolerance(body, id, 0.0, false, false)?;
        }
    }
    let left_valid = check_brep(&mut k, &mut left, CheckLevel::Level2)?.is_valid();
    let right_valid = check_brep(&mut k, &mut right, CheckLevel::Level2)?.is_valid();
    let accepted = report_union("wr619-zero-zones", boolean_union(&mut k, left, right), report_status).is_ok();
    println!("wr619-zero-zones\t{}\t{}\t{}", u8::from(left_valid), u8::from(right_valid), u8::from(accepted));
    pocket_union_refusals(make_kernel, report_status)?;
    Ok(())
}

// Rotated operand of wr_619_union_solid_leak.rs.
fn tilted_cube(k: &mut Kernel) -> solidcore::Result<Brep> {
    tilted_box(k, 0.0, 4.0, 1.5e-5)
}

fn tilted_box(k: &mut Kernel, z: f64, height: f64, gap: f64) -> solidcore::Result<Brep> {
    let origin = Point3::new(0.0, 0.0, 0.0);
    let mut bx = create_box(k, origin, 4.0, 4.0, height)?;
    api_rotate(k, Some(TransformObject::Brep(&mut bx)), origin,
        Vec3::new(0.0, 0.0, 1.0), 0.1_f64.atan().to_degrees())?;
    let half = gap / 0.1;
    api_translate(k, Some(TransformObject::Brep(&mut bx)),
        Vec3::new((2.0 - half) - half, 20.0 - gap, z))?;
    Ok(bx)
}

// The pocket and notch fixtures from wr_619_union_solid_leak.rs.
fn pocket_union_refusals(make_kernel: fn() -> Kernel, report_status: bool) -> solidcore::Result<()> {
    for (name, low, high, z, height) in [
        ("pocket", 0.5, 3.5, 1.0, 2.0),
        ("notch", 2.0, 5.0, 2.5, 1.0),
    ] {
        for remote in ["none", "first", "second"] {
            let mut k = make_kernel();
            let stock = create_box(&mut k, Point3::new(-2.0, 16.0, 0.0), 12.0, 4.0, 4.0)?;
            let cut = create_box(&mut k, Point3::new(2.0, 19.0, low), 1.0, 2.0, high - low)?;
            let mut first = boolean_difference(&mut k, stock, cut)?;
            let mut second = tilted_box(&mut k, z, height, 5e-6)?;
            if remote != "none" {
                let separate = create_box(&mut k, Point3::new(40.0, 40.0, 0.0), 2.0, 2.0, 2.0)?;
                if remote == "first" {
                    first = boolean_union(&mut k, first, separate)?;
                } else {
                    second = boolean_union(&mut k, second, separate)?;
                }
            }
            let key = format!("wr619-{name}-{remote}");
            let result = report_union(&key, boolean_union(&mut k, first, second), report_status);
            let refused = result.err().is_some_and(|e| matches!(
                e.failure().map(|f| &f.reason),
                Some(Reason::Boolean(BooleanFailure::SolidLeaks { .. }))
            ));
            println!("{key}\t{}", u8::from(refused));
        }
    }
    Ok(())
}

fn report_union(
    key: &str,
    result: solidcore::Result<Brep>,
    report_status: bool,
) -> solidcore::Result<Brep> {
    if report_status {
        let value = match &result {
            Ok(_) => json!({ "accepted": true }),
            Err(error) => json!({ "accepted": false, "refusal": failure_detail(error) }),
        };
        println!("record\t{key}\t{value}");
    }
    result
}

fn failure_detail(error: &SolidError) -> Value {
    json!({
        "kind": format!("{:?}", error.kind()),
        "operation": error.operation(),
        "reason": error.failure().map(|failure| format!("{:?}", failure.reason)),
        "status": error.sm_status(),
        "cause": error.cause().map(failure_detail),
    })
}
