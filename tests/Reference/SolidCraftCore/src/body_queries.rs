// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::{Brep, Kernel, Point3};
use solidcore::mass::enclosure::VolumeSign;
use solidcore::primitive::api_primitives::{create_box, create_cylinder, create_planar_circle};
use solidcore::query::{distance_across_surface, nearer_line_meeting};
use solidcore::topology::brep::p2::ArenaNotifyState;
use solidcore::topology::brep::p3::new_brep;
use solidcore::topology::brep::p9::make_shell_vertex;
use solidcore::topology::brep::validation::soundness;
use solidcore::topology::shell::ShellMembers;
use solidcore_ops::measure::FaceLineHit;
use solidcore_ops::{Body, make_box, make_cone, make_cylinder, make_sphere, make_torus, session};
use solidcore_record::brep::{Curve, Surface};
use std::error::Error;

fn main() -> Result<(), Box<dyn Error>> {
    session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())?;
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let box_body = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    emit_soundness("sound-box", &mut k, box_body)?;
    let mut reversed = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    let shells: Vec<_> = reversed.shells().iter().map(|(id, shell)| (id, shell.members.clone())).collect();
    for (target, source) in [(0, 1), (1, 0)] {
        let target = shells[target].0;
        let members = shells[source].1.clone();
        if let ShellMembers::Faceuses(sides) = &members {
            for &side in sides {
                reversed.faceuse_mut(side)?.shell = Some(target);
            }
        }
        reversed.shell_mut(target)?.members = members;
    }
    emit_soundness("sound-reversed", &mut k, reversed)?;
    let sheet = create_planar_circle(&mut k, Point3::ZERO, 2.)?;
    emit_soundness("sound-sheet", &mut k, sheet)?;
    let cylinder = create_cylinder(&mut k, Point3::ZERO, 2., 3.)?;
    emit_soundness("sound-cylinder", &mut k, cylinder)?;
    let empty = new_brep(&mut k, 1e-5, 1e-5)?;
    let mut points = new_brep(&mut k, 1e-5, 1e-5)?;
    let mut state = ArenaNotifyState::new(&points);
    make_shell_vertex(&mut points, None, Point3::new(1., 2., 3.), &mut state.env(None))?;
    emit_soundness("sound-empty", &mut k, empty)?;
    emit_soundness("sound-point", &mut k, points)?;

    let bx = make_box([0.; 3], [10.; 3])?;
    let cylinder = make_cylinder([0.; 3], 5., 20.)?;
    let cone = make_cone([0.; 3], 6., 2., 8.)?;
    let sphere = make_sphere([1., 2., 3.], 2.)?;
    let torus = make_torus([0.; 3], 10., 2.)?;
    let tube = make_spline_tube()?;
    let x = [1., 0., 0.];
    let z = [0., 0., 1.];
    for (key, body, point, direction, side_only) in [
        ("line-box", &bx, [5., 5., 5.], x, false),
        ("line-box-oblique", &bx, [5., 5., 5.], [0.6, 0., 0.8], false),
        ("line-box-coplanar", &bx, [5., 5., 10.], x, false),
        ("line-box-miss", &bx, [5., 11., 5.], x, false),
        ("line-cylinder", &cylinder, [0., 0., 10.], [3., 0., 0.], true),
        ("line-cylinder-huge-direction", &cylinder, [0., 3., 10.], [1e200, 0., 0.], true),
        ("line-cylinder-seam-along", &cylinder, [5., 0., 10.], z, false),
        ("line-cylinder-tangent", &cylinder, [0., 5., 10.], x, true),
        ("line-cylinder-near-axial", &cylinder, [5., 0., 10.], [1e-6, 0., 1.], true),
        ("line-cone", &cone, [0., 0., 4.], x, false),
        ("line-sphere", &sphere, [1.72, 2.96, 3.], z, false),
        ("line-torus", &torus, [0.; 3], x, false),
        ("line-spline-tube", &tube, [-20., 3., 4.], x, false),
    ] {
        emit_hits(key, body, point, direction, side_only)?;
    }

    let (record, order) = cylinder.to_record()?;
    let side = record.faces.iter().position(|face| matches!(&face.surface, Surface::Cylinder { .. } | Surface::Cone { .. }))
        .ok_or("no cylinder side")?;
    for (key, through, tie) in [("nearest-exact", [0., 0., 10.], 1e-8), ("nearest-behind", [-0.125, 0., 10.], 0.125),
        ("nearest-tolerance", [-0.125, 0., 10.], 0.25),
        ("nearest-outside-tolerance", [-0.125, 0., 10.], 0.25 - 1e-10), ("nearest-miss", [0., 6., 10.], 0.)] {
        print!("{key}");
        if let Some(point) = cylinder.face_line_nearest(&order, side, through, x, tie)? {
            for value in point { print!("\t{value:.17e}"); }
        }
        println!();
    }

    for (key, ahead, behind) in [("choose-nearer", Some(3.), Some(2.)), ("choose-tied", Some(2.), Some(2.)),
        ("choose-behind", None, Some(4.)), ("choose-ahead", Some(5.), None), ("choose-miss", None, None)] {
        print!("{key}");
        if let Some(distance) = nearer_line_meeting(ahead, behind) { print!("\t{distance:.17e}"); }
        println!();
    }
    for (key, point, target) in [("across-normal", Point3::new(0., 0., 1.), Point3::new(3., 0., 3.)),
        ("across-on-surface", Point3::ZERO, Point3::new(3., 4., 0.)),
        ("across-threshold", Point3::new(0., 0., 1e-12), Point3::new(3., 4., 1e-12))] {
        println!("{key}\t{:.17e}", distance_across_surface(point, Point3::ZERO, target));
    }
    Ok(())
}

fn make_spline_tube() -> Result<Body, Box<dyn Error>> {
    let corner_weight = std::f64::consts::FRAC_1_SQRT_2;
    let ring = |z: f64| Curve::RationalSpline {
        knots: vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.],
        homogeneous: [(5., 0., 1.), (5., 5., corner_weight), (0., 5., 1.), (-5., 5., corner_weight),
            (-5., 0., 1.), (-5., -5., corner_weight), (0., -5., 1.), (5., -5., corner_weight), (5., 0., 1.)]
            .map(|(x, y, w)| [x * w, y * w, z * w, w]).to_vec(),
    };
    let sheet = solidcore_ops::surface::ruled(&ring(0.), &ring(10.), false)?;
    Ok(Body::from_record(&sheet, false)?.0)
}

fn emit_soundness(key: &str, k: &mut Kernel, mut body: Brep) -> Result<(), Box<dyn Error>> {
    let report = soundness(k, &mut body)?;
    let sign = match report.volume {
        Some(VolumeSign::Positive(_)) => 1,
        Some(VolumeSign::Negative(_)) => -1,
        Some(VolumeSign::Undecided(_)) => 0,
        None => 2,
    };
    println!("{key}\t{}\t{}\t{}\t{sign}\t{}\t{}", u8::from(report.check.is_valid()),
        u8::from(report.manifold), u8::from(report.empty), u8::from(report.sound(false)), u8::from(report.sound(true)));
    Ok(())
}

fn emit_hits(key: &str, body: &Body, through: [f64; 3], direction: [f64; 3], side_only: bool) -> Result<(), Box<dyn Error>> {
    let (record, order) = body.to_record()?;
    let mut hits: Vec<FaceLineHit> = Vec::new();
    for (face, entry) in record.faces.iter().enumerate() {
        if !side_only || matches!(&entry.surface, Surface::Cylinder { .. } | Surface::Cone { .. }) {
            hits.extend(body.face_line_hits(&order, face, through, direction)?);
        }
    }
    hits.sort_by(|a, b| a.parameter.total_cmp(&b.parameter));
    print!("{key}");
    for hit in hits {
        for value in std::iter::once(hit.parameter).chain(hit.point) { print!("\t{value:.17e}"); }
    }
    println!();
    Ok(())
}
