// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises closed sheet, exterior and nested-region healing on authored region lists.

use solidcore::{
    Brep, EntityRef, Kernel, Result, Vec3,
    boolean::api_brep::boolean,
    curve::{curve::Curve, line::Line},
    geom::{a_object::BooleanOperation, assert_array::labels::SHELL_TYPE, context::{ALL_MARKS, MarkLock}},
    heal::{face_props::HealerOpType, heal_data::p2::HealData},
    kernel::UpstreamFixes,
    primitive::{api_primitives::{create_box, create_cylinder, create_planar_circle}, api_trim_ops::create_planar_faces},
    topology::{Region, RegionId, ShellId, brep::{outer_shells::outer_shells, p1::{self, HealLoopHandle}, p2::RegionNotifyState,
        p3::split_disconnected_shells,
        validation::{CheckLevel, check_brep}},
        face::p2::face_side_regions, shell::ShellMembers, topology_traverser::Marks},
};
use std::collections::BTreeMap;

fn main() -> Result<()> {
    for case in ["no-regions", "two-empty-regions", "unmarked-sheet", "sheet", "box", "void-interior", "wrong-exterior",
        "wrong-head", "cylinder", "multi-void", "multi-solid", "nested-cavity", "nested-island",
        "nested-disjoint", "nested-sheet", "nested-wrong-head"] {
        let mut kernel = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
        let mut body = make_body(&mut kernel, case)?;
        let order = canonical_order(&mut kernel, &body, case)?;
        let outer = outer_shells(&body)?;
        match case {
            "unmarked-sheet" => body.set_infinite_region_record(None),
            "sheet" => body.region_mut(order[0])?.set_is_void(0),
            "void-interior" => body.region_mut(order[1])?.set_is_void(1),
            "wrong-exterior" | "cylinder" => {
                body.set_infinite_region_record(Some(order[1]));
                body.set_region_list_head(Some(order[1]));
                body.region_mut(order[1])?.set_is_void(1);
                body.region_mut(order[0])?.set_is_void(0);
            }
            "wrong-head" | "nested-wrong-head" => body.set_region_list_head(Some(order[1])),
            "multi-void" | "multi-solid" => {
                body.set_infinite_region_record(Some(order[2]));
                body.set_region_list_head(Some(order[2]));
                body.region_mut(order[2])?.set_is_void(if case == "multi-void" { 1 } else { 0 });
                body.region_mut(order[0])?.set_is_void(0);
            }
            "nested-cavity" | "nested-island" | "nested-disjoint" => {
                for (depth, &id) in order.iter().enumerate().skip(1) {
                    let region = body.region_mut(id)?;
                    region.set_is_void(i32::from(depth % 2 == 1 || case == "nested-disjoint"));
                    region.shells.reverse();
                }
            }
            _ => {}
        }
        emit(case, "before", read_regions(&body, &order, &outer)?);
        let result = if case.starts_with("nested-") {
            p1::set_region_is_void_flags_for_nested_solids(&mut kernel, &mut body)
        } else {
            let healer = HealData::<EntityRef>::new();
            healer.fix_infinite_region(&mut kernel, &mut body, HealerOpType::FixInfiniteRegions)
        };
        let succeeded = match result {
            Ok(()) => true,
            Err(_) if matches!(case, "no-regions" | "two-empty-regions" | "unmarked-sheet" | "nested-wrong-head") =>
                false,
            Err(error) => return Err(error),
        };
        let raw_exterior_void = body.infinite_region().map(|id| body.region(id).map(|r| r.is_void())).transpose()?.unwrap_or(-1);
        emit(case, "result", [i32::from(succeeded), raw_exterior_void]);
        emit(case, "after", read_regions(&body, &order, &outer)?);
    }
    for case in ["open", "separated", "closed-box", "closed-cylinder", "disjoint-combined", "disjoint-reversed",
        "disjoint-transverse", "disjoint-separate"] {
        observe_sheet_repair(case)?;
    }
    for case in ["exterior-sheets", "exterior-three", "separate", "bounded-void", "cavity", "cavity-first"] {
        observe_disconnected_shells(case)?;
    }
    Ok(())
}

fn observe_sheet_repair(case: &str) -> Result<()> {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut b = match case {
        "open" => create_planar_circle(&mut k, Vec3::ZERO, 2.)?,
        "closed-cylinder" => create_cylinder(&mut k, Vec3::ZERO, 2., 4.)?,
        "disjoint-combined" | "disjoint-separate" => make_body(&mut k, "nested-disjoint")?,
        "disjoint-reversed" => disjoint_boxes(&mut k, Vec3::new(-5., 0., 0.))?,
        "disjoint-transverse" => disjoint_boxes(&mut k, Vec3::new(0., 5., 0.))?,
        _ => create_box(&mut k, Vec3::ZERO, 2., 3., 4.)?,
    };
    if case.starts_with("closed-") || case.starts_with("disjoint-") {
        collapse_shells(&mut b, case == "disjoint-separate")?;
    }
    let label = format!("sheet-repair-{case}");
    let faces = p1::faces(&b, None)?;
    emit(&label, "input", read_sheet_repair(&b, &faces)?);
    let mut data = HealData::<HealLoopHandle>::with_targets(&p1::vertices(&b, None)?, &p1::edges(&b, None)?, &faces);
    data.cache_face_props_gaps(&k, &mut b, HealerOpType::CacheFacepropsGaps)?;
    data.done_heal_op = HealerOpType::FixBadgaps;
    data.cache_face_props_stage2(&k, &mut b, HealerOpType::CacheFaceprops2)?;
    let candidates = data.face_props_sheets.base.prob_array.len();
    if case.starts_with("disjoint-") && case != "disjoint-separate" {
        let mut direct = b.clone_standing_for_self()?;
        let seed = direct.face(faces[0])?.faceuse.unwrap();
        let mut notify = RegionNotifyState::new(&direct);
        let split = solidcore::topology::brep::p6::test_closure_split_region_attempt(
            &mut k, &mut direct, &mut Marks::default(), &mut notify.env(), true, seed)?;
        emit(&label, "partial", [usize::from(split.status.is_err()), usize::from(split.shell.is_some()),
            usize::from(split.region.is_some())]);
    }
    let mut state = RegionNotifyState::new(&b);
    let mut lock = MarkLock::new(std::slice::from_mut(&mut k.context), 0, ALL_MARKS)?;
    let result = data.fix_bad_sheets(&mut k, &mut b, &mut Marks::default(), &mut state.env(), &lock, HealerOpType::FixBadsheets);
    lock.release(std::slice::from_mut(&mut k.context))?;
    result?;
    emit(&label, "attempts", [candidates as u64, data.ran_region_test_closure_cnt,
        data.new_shells_from_closed_sheets.len() as u64, data.new_regions_from_closed_sheets.len() as u64]);
    emit(&label, "output", read_sheet_repair(&b, &faces)?);
    let check = check_brep(&mut k, &mut b, CheckLevel::Level0)?;
    let disconnected = check.reports.reports().iter()
        .filter(|r| r.reporting_type == SHELL_TYPE && r.test_index == 22 && !r.ok).count();
    emit(&label, "disconnected", [disconnected]);
    if disconnected != 0 {
        split_disconnected_shells(&mut k, &mut b)?;
        emit(&label, "shell-cleanup", read_sheet_repair(&b, &faces)?);
    }
    Ok(())
}

fn observe_disconnected_shells(case: &str) -> Result<()> {
    let name = format!("disconnected-shells-{case}");
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut b = match case {
        "exterior-sheets" => {
            let mut curves = Vec::new();
            for x in [0., 4.] {
                let corners = [Vec3::new(x, 0., 0.), Vec3::new(x + 1., 0., 0.),
                    Vec3::new(x + 1., 1., 0.), Vec3::new(x, 1., 0.)];
                for i in 0..4 {
                    curves.push(Curve::from(Line::create_line_segment(3, corners[i], corners[(i + 1) % 4], None)?));
                }
            }
            create_planar_faces(&mut k, &curves)?
        }
        "exterior-three" => {
            let first = disjoint_boxes(&mut k, Vec3::new(5., 0., 0.))?;
            let third = create_box(&mut k, Vec3::new(10., 0., 0.), 2., 3., 4.)?;
            boolean(&mut k, first, third, BooleanOperation::Union)?.result
        }
        "cavity" | "cavity-first" => {
            let cavity = make_body(&mut k, "nested-cavity")?;
            let far = create_box(&mut k, Vec3::new(20., 0., 0.), 2., 3., 4.)?;
            boolean(&mut k, cavity, far, BooleanOperation::Union)?.result
        }
        _ => disjoint_boxes(&mut k, Vec3::new(5., 0., 0.))?,
    };
    let infinity = b.infinite_region().unwrap();
    let mut grouped_region = None;
    if matches!(case, "exterior-sheets" | "exterior-three") {
        let shells = b.region(infinity)?.shells.clone();
        assert!(shells.len() > 1, "the fixture has separate exterior shells");
        merge_shell_members(&mut b, shells[0], &shells[1..])?;
        b.region_mut(infinity)?.shells = vec![shells[0]];
    } else if matches!(case, "cavity" | "cavity-first" | "bounded-void") {
        let materials: Vec<_> = p1::regions(&b, None)?.into_iter()
            .filter(|&id| id != infinity && b.region(id).unwrap().is_void() == 0).collect();
        assert_eq!(materials.len(), 2);
        let keep = *materials.iter().max_by_key(|&&id| b.region(id).unwrap().shells.len()).unwrap();
        let absorbed = *materials.iter().find(|&&id| id != keep).unwrap();
        let first = outer_shells(&b)?[&keep];
        let other = b.region(absorbed)?.shells[0];
        merge_shell_members(&mut b, first, &[other])?;
        b.remove_region_record(absorbed)?;
        if case == "cavity-first" {
            b.region_mut(keep)?.shells.reverse();
        }
        if case == "bounded-void" {
            b.region_mut(keep)?.set_is_void(1);
        }
        grouped_region = Some(keep);
    }
    b.refresh_cached_topology();
    let faces = p1::faces(&b, None)?;
    emit(&name, "before", read_sheet_repair(&b, &faces)?);
    let initial = grouped_region.map(|region| (region, b.region(region).unwrap().shells[0]));
    split_disconnected_shells(&mut k, &mut b)?;
    emit(&name, "after", read_sheet_repair(&b, &faces)?);
    let retained = initial.is_none_or(|(region, shell)| b.shell(shell).unwrap().region == Some(region));
    let outer_first = grouped_region.map_or(0, |region| {
        b.region(region).unwrap().shells.iter()
            .position(|shell| outer_shells(&b).unwrap().get(&region) == Some(shell)).map_or(0, |i| i + 1)
    });
    let unchanged_shells = b.shells().len();
    split_disconnected_shells(&mut k, &mut b)?;
    emit(&name, "layout", [usize::from(retained), outer_first, usize::from(b.shells().len() == unchanged_shells)]);
    Ok(())
}

fn merge_shell_members(b: &mut Brep, head: ShellId, rest: &[ShellId]) -> Result<()> {
    let mut faces = b.shell(head)?.get_faceuses()?;
    for &shell in rest {
        let members = b.shell(shell)?.get_faceuses()?;
        for &side in &members {
            b.faceuse_mut(side)?.shell = Some(head);
        }
        faces.extend(members);
        b.remove_shell_record(shell)?;
    }
    b.shell_mut(head)?.members = ShellMembers::Faceuses(faces);
    Ok(())
}

fn collapse_shells(b: &mut Brep, retain_shells: bool) -> Result<()> {
    let exterior = b.infinite_region().unwrap();
    let outside = b.region(exterior)?.shells.clone();
    let interiors = b.regions().ids().filter(|&id| id != exterior).collect::<Vec<_>>();
    let home = outside[0];
    let mut uses = b.shell(home)?.get_faceuses()?;
    let mut shells = outside[1..].to_vec();
    for &id in &interiors {
        shells.extend(b.region(id)?.shells.iter().copied());
    }
    if retain_shells {
        for &shell in &shells {
            b.shell_mut(shell)?.region = Some(exterior);
        }
        b.region_mut(exterior)?.shells = [vec![home], shells].concat();
    } else {
        for shell in shells {
            let members = b.shell(shell)?.get_faceuses()?;
            for &fu in &members {
                b.faceuse_mut(fu)?.shell = Some(home);
            }
            uses.extend(members);
            b.remove_shell_record(shell)?;
        }
        b.shell_mut(home)?.members = ShellMembers::Faceuses(uses);
        b.region_mut(exterior)?.shells = vec![home];
    }
    for region in interiors {
        b.remove_region_record(region)?;
    }
    b.refresh_cached_topology();
    Ok(())
}

fn read_sheet_repair(b: &Brep, faces: &[solidcore::FaceId]) -> Result<Vec<usize>> {
    let mut same = 0;
    for &face in faces {
        let [a, c] = face_side_regions(b, face)?;
        same += usize::from(a == c);
    }
    let exterior = b.infinite_region().unwrap();
    let mut bounded: Vec<_> = b.regions().ids().filter(|&id| id != exterior).collect();
    let mut sizes = Vec::new();
    for region in bounded.drain(..) {
        let item = b.region(region)?;
        let mut size = 0;
        for &shell in &item.shells {
            size += b.shell(shell)?.get_faceuses()?.len();
        }
        sizes.push((item.is_void() != 0, size));
    }
    sizes.sort_unstable();
    let mut row = vec![b.regions().len(), b.shells().len(), same, b.region(exterior)?.shells.len()];
    row.extend(sizes.into_iter().flat_map(|(void, size)| [usize::from(void), size]));
    Ok(row)
}

fn make_body(k: &mut Kernel, case: &str) -> Result<Brep> {
    match case {
        "no-regions" => Ok(Brep::new()),
        "two-empty-regions" => {
            let mut body = Brep::new();
            let exterior = body.add_region_record(Region { in_brep: true, ..Region::default() })?;
            body.add_region_record(Region { in_brep: true, ..Region::default() })?;
            body.set_infinite_region_record(Some(exterior));
            body.region_mut(exterior)?.set_is_void(1);
            Ok(body)
        }
        "sheet" | "unmarked-sheet" | "nested-sheet" => create_planar_circle(k, Vec3::ZERO, 2.),
        "cylinder" => create_cylinder(k, Vec3::ZERO, 2., 4.),
        "multi-void" | "multi-solid" | "nested-cavity" | "nested-island" => {
            let outer = create_box(k, Vec3::ZERO, 12., 12., 12.)?;
            let inner = create_box(k, Vec3::new(4., 4., 4.), 2., 2., 2.)?;
            let cavity = boolean(k, outer, inner, BooleanOperation::Difference)?.result;
            if case == "nested-cavity" {
                return Ok(cavity);
            }
            let island = create_box(k, Vec3::new(4.5, 4.5, 4.5), 1., 1., 1.)?;
            Ok(boolean(k, cavity, island, BooleanOperation::Union)?.result)
        }
        "nested-disjoint" => disjoint_boxes(k, Vec3::new(5., 0., 0.)),
        _ => create_box(k, Vec3::ZERO, 2., 3., 4.),
    }
}

fn disjoint_boxes(k: &mut Kernel, offset: Vec3) -> Result<Brep> {
    let first = create_box(k, Vec3::ZERO, 2., 3., 4.)?;
    let second = create_box(k, offset, 2., 3., 4.)?;
    Ok(boolean(k, first, second, BooleanOperation::Union)?.result)
}

fn canonical_order(k: &mut Kernel, b: &Brep, case: &str) -> Result<Vec<RegionId>> {
    let Some(infinite) = b.infinite_region() else { return Ok(Vec::new()); };
    if matches!(case, "multi-void" | "multi-solid" | "nested-cavity" | "nested-island") {
        let map = outer_shells(b)?;
        let mut region = infinite;
        let mut order = vec![region];
        for _ in 1..b.regions().len() {
            let shell = b.region(region)?.shells.iter().copied().find(|&id| map.get(&region) != Some(&id)).unwrap();
            let mate = b.shell(shell)?.mated_shells(k, b)?[0];
            region = b.shell(mate)?.region.unwrap();
            order.push(region);
        }
        return Ok(order);
    }
    p1::regions(b, None)
}

fn read_regions(body: &Brep, canonical: &[RegionId], outer: &BTreeMap<RegionId, ShellId>) -> Result<Vec<usize>> {
    let mut result = Vec::new();
    for id in p1::regions(body, None)? {
        let region = body.region(id)?;
        let exterior = Some(id) == body.infinite_region();
        let enclosing_position = outer.get(&id)
            .and_then(|shell| region.shells.iter().position(|item| item == shell)).map_or(0, |i| i + 1);
        result.extend([canonical.iter().position(|&r| r == id).unwrap(), usize::from(exterior),
            // The managed model encodes the exterior by a distinct effective void state.
            usize::from(exterior || region.is_void() != 0), region.shells.len(), enclosing_position]);
    }
    Ok(result)
}

fn emit<T: std::fmt::Display>(case: &str, name: &str, values: impl IntoIterator<Item = T>) {
    print!("{case}-{name}");
    for value in values { print!("\t{value}"); }
    println!();
}
