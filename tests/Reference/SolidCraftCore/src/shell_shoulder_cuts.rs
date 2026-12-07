// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar and rounded rib regressions from issue_2350_shell_offset_construction.rs
// and issue_460_open_shell_rounds_thicker_than_wall.rs.

use solidcore::blend::fillet_executive::api::fillet_edges;
use solidcore::boolean::api_brep::{boolean_difference, boolean_union};
use solidcore::curve::curve::Curve;
use solidcore::error::EntityRef;
use solidcore::geom::attribute::{Attribute, Behavior};
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::enclosure::enclose_volume;
use solidcore::mass::integrator::properties::{brep_area, brep_mass_properties_default};
use solidcore::math::Vec3;
use solidcore::nurbs::b_spline_surface::BSplineSurface;
use solidcore::nurbs::srf_basic::Direction;
use solidcore::nurbs::srf_tool::p1::insert_knot;
use solidcore::offset::offset_executive::p2::{OffsetOptions, ShellOptions, shell_brep_simple};
use solidcore::primitive::api_curves::create_line_segment;
use solidcore::primitive::api_primitives::create_box;
use solidcore::surface::surface::SurfaceKind;
use solidcore::sweep::api_brep::create_linear_sweep;
use solidcore::topology::brep::mirror::transform_matrix;
use solidcore::topology::brep::validation::soundness;
use solidcore::topology::face::p1::set_surface;
use solidcore::{Kernel, Point3};
use std::error::Error;

const ROUND_ATTRIBUTE: u64 = 30_001;

fn rounded_rib(k: &mut Kernel, double_round: bool) -> solidcore::Result<solidcore::topology::Brep> {
    let (mut body, radius) = if double_round {
        let stock = create_box(k, Point3::ZERO, 40., 20., 10.)?;
        let rib = create_box(k, Point3::new(0., 0., 10.), 40., 3., 10.)?;
        (boolean_union(k, stock, rib)?, 0.75)
    } else {
        (create_box(k, Point3::ZERO, 20., 20., 20.)?, 2.)
    };
    let picks = body.edges().iter().filter_map(|(id, edge)| {
        let c = edge.curve.as_ref()?;
        let a = c.evaluate_point(k, edge.interval.min()).ok()?;
        let b = c.evaluate_point(k, edge.interval.max()).ok()?;
        let on_top = (a.z - 20.).abs() < 1e-9 && (b.z - 20.).abs() < 1e-9;
        let along = if double_round { (a.y - b.y).abs() < 1e-9 } else { a.x.abs() < 1e-9 && b.x.abs() < 1e-9 };
        (on_top && along).then_some(id)
    }).collect::<Vec<_>>();
    assert_eq!(picks.len(), if double_round { 2 } else { 1 });
    fillet_edges(k, &mut body, &picks, radius, 1, 1, 1.)?;
    if double_round {
        Ok(body)
    } else {
        let tool = create_box(k, Point3::new(2., -1., 14.), 20., 22., 8.)?;
        boolean_difference(k, body, tool)
    }
}

fn refine_round(k: &Kernel, body: &mut solidcore::topology::Brep) -> solidcore::Result<()> {
    let id = body.faces().ids()
        .find(|&id| body.find_attribute(EntityRef::Face(id), ROUND_ATTRIBUTE).is_some())
        .expect("round face");
    let face = body.face(id)?;
    let modeled_domain = face.uv_domain;
    let kind = face.surface.as_ref().expect("round support").kind_with_nurb(k)?;
    let base = match kind {
        SurfaceKind::BSpline(surface) => surface,
        SurfaceKind::Cone(surface) => surface.rev().base(),
        SurfaceKind::SurfOfRevolution(surface) => surface.base(),
        _ => panic!("unexpected round support {kind:?}"),
    };
    let net = base.gw_nurb().expect("round NURBS");
    let u = net.u_knots();
    let v = net.v_knots();
    let refine_u = u[0] + 0.37 * (u[u.len() - 1] - u[0]);
    let refine_v = v[0] + 0.61 * (v[v.len() - 1] - v[0]);
    let net = insert_knot(net, refine_u, net.degrees().0, Direction::U)?;
    let net = insert_knot(&net, refine_v, 1, Direction::V)?;
    let owner = body.owner_identity(EntityRef::Face(id));
    set_surface(k, body, id, owner, BSplineSurface::from_nurb(net, false).into(), true)?;
    body.face_mut(id)?.uv_domain = modeled_domain;
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    for (key, wall, opening) in [
        ("meeting", 0.5, Some((2, 0.0))),
        ("crossed", 1.0, Some((2, 0.0))),
        ("thicker", 2.0, Some((2, 0.0))),
        ("closed", 1.0, None),
        ("sharp", 1.0, Some((2, 0.0))),
        ("tilted", 1.0, Some((2, 0.0))),
        ("below-half", 0.4, Some((2, 0.0))),
        ("open-persistent", 0.5, Some((0, 0.0))),
        ("open-seed", 0.5, Some((0, 1.0))),
        ("planar-multi", 1.0, Some((2, 0.0))),
        ("one-round-meeting", 1.0, Some((2, 0.0))),
        ("one-round-crossing", 2.0, Some((2, 0.0))),
        ("one-round-closed", 1.0, None),
        ("one-round-multi", 1.0, Some((2, 0.0))),
        ("two-round-crossing", 1.6, Some((2, 0.0))),
        ("two-round-thicker", 2.0, Some((2, 0.0))),
        ("two-round-multi", 1.6, Some((2, 0.0))),
        ("one-round-tilted", 1.0, Some((2, 0.0))),
        ("one-round-closed-tilted", 1.0, None),
        ("two-round-tilted", 1.6, Some((2, 0.0))),
        ("one-round-refined", 1.0, Some((2, 0.0))),
        ("one-round-refined-tilted", 1.0, Some((2, 0.0))),
    ] {
        let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
        let corner = if key == "sharp" { 20.0 } else { 19.0 };
        let outline = [(0., 0.), (20., 0.), (20., 14.), (1., 14.), (1., 20.), (0., corner)];
        let edges = outline.iter().zip(outline.iter().cycle().skip(1))
            .map(|(&(x, z), &(a, b))| create_line_segment(Vec3::new(x, 0., z), Vec3::new(a, 0., b)).map(Curve::from))
            .collect::<solidcore::Result<Vec<_>>>()?;
        let refs = edges.iter().map(Some).collect::<Vec<_>>();
        let mut source = if key.contains("-round-") {
            rounded_rib(&mut k, key.starts_with("two-"))?
        } else {
            create_linear_sweep(&mut k, &refs, Vec3::Y, 20., true)?
        };
        let rounded_faces = source.faces().iter().filter_map(|(id, face)| {
            face.surface.as_ref().and_then(|surface| (!matches!(surface.kind(), SurfaceKind::Plane(_))).then_some(id))
        }).collect::<Vec<_>>();
        for &id in &rounded_faces {
            source.add_attribute(EntityRef::Face(id), Attribute::new(ROUND_ATTRIBUTE, Behavior::Copy))?;
        }
        let mut open = Vec::new();
        if let Some((axis, value)) = opening {
            let far_axis = if key.starts_with("two-") { 1 } else { 0 };
            let multi = key.ends_with("-multi");
            for (id, face) in source.faces().iter() {
                let Some(surface) = &face.surface else { continue };
                if matches!(surface.kind(), SurfaceKind::Plane(_)) {
                    let p = surface.evaluate_point(&k, face.uv_domain.mid())?;
                    let at = [p.x, p.y, p.z];
                    if (at[axis] - value).abs() < 1e-6 || multi && (at[far_axis] - 20.).abs() < 1e-6 {
                        open.push(id);
                    }
                }
            }
            assert_eq!(open.len(), if multi { 2 } else { 1 }, "{key}");
        }
        if key == "tilted" {
            transform_matrix(&mut k, &mut source, &[
                [0.6, 0.8, 0., 0.], [-0.48, 0.36, 0.8, 0.], [0.64, -0.48, 0.6, 0.], [17., -8., 5., 1.],
            ], true)?;
        }
        let options = ShellOptions {
            offset: OffsetOptions { distance: -wall, extend_convex_edges: true, merge_results: true },
            create_offset_solid: false,
            merge_sheet_side_walls: false,
        };
        match shell_brep_simple(&mut k, &source, options, &open) {
            Ok(mut body) => {
                if key.contains("-refined") {
                    refine_round(&k, &mut body)?;
                }
                if key.ends_with("-tilted") {
                    transform_matrix(&mut k, &mut body, &[
                        [0.6, 0.8, 0., 0.], [-0.48, 0.36, 0.8, 0.], [0.64, -0.48, 0.6, 0.], [17., -8., 5., 1.],
                    ], true)?;
                }
                let checked = soundness(&mut k, &mut body)?.sound(true);
                let area = brep_area(&k, &mut body, 1e-8)?;
                let volume = brep_mass_properties_default(&k, &mut body, 1e-8, 1., Point3::ZERO)?.properties.volume;
                let retained_rounds = body.faces().ids()
                    .filter(|&id| body.find_attribute(EntityRef::Face(id), ROUND_ATTRIBUTE).is_some()).count();
                print!("{key}\t{}\t{}\t{}\t{}\t{}\t{area:.17e}\t{volume:.17e}\t{}\t{retained_rounds}", u8::from(checked),
                    body.faces().len(), body.edges().len(), body.vertices().len(), body.regions().len(), rounded_faces.len());
                if !rounded_faces.is_empty() {
                    let bounds = enclose_volume(&k, &mut body, 1.0)?;
                    print!("\t{:.17e}\t{:.17e}", bounds.lo, bounds.hi);
                }
                println!();
            }
            Err(error) => {
                eprintln!("{key}: {error}");
                println!("{key}\t-1");
            }
        }
    }
    Ok(())
}
