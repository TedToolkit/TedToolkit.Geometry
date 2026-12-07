use solidcore::{
    Brep, Kernel, Point3, Result,
    curve::{curve::Curve, line::Line},
    geom::extent1d::Extent1d,
    primitive::api_primitives::{create_box, create_cylinder, create_planar_circle},
    topology::{FaceuseId, ShellId, brep::{
        p2::{ArenaNotifyState, RegionNotifyState},
        p5::{create_wire_edge_from_curve, glue_vertices},
        p6::test_closure_split_region,
        p9::make_shell_vertex,
    }, edge, shell::{ShellMembers, wire_edges}, topology_traverser::Marks},
};

fn main() -> Result<()> {
    let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    for (key, outward, search, curved, add_members) in [
        ("inside-box", false, true, false, false),
        ("outside-box", true, true, false, false),
        ("keep-exterior", true, false, false, false),
        ("inside-cylinder", false, true, true, false),
        ("redistribute-from-inside", false, true, false, true),
        ("redistribute-from-outside", true, true, false, true),
    ] {
        let mut b = if curved { create_cylinder(&mut k, Point3::ZERO, 2., 4.)? }
            else { create_box(&mut k, Point3::ZERO, 2., 3., 4.)? };
        let (outside, inside) = collapse_region(&mut b)?;
        let mut probes = Vec::new();
        if add_members {
            let mut state = ArenaNotifyState::new(&b);
            for x in [1., 3.] {
                let (shell, _) = make_shell_vertex(&mut b, None, Point3::new(x, 0.7, 0.8), &mut state.env(None))?;
                probes.push(shell);
            }
            for x in [1., 3.] {
                let line = Curve::from(Line::create_line_segment(3, Point3::new(x, 1.7, 1.8), Point3::new(x, 2.2, 1.8), None)?);
                create_wire_edge_from_curve(&mut k, &mut b, line, Extent1d::from_min_max(0., 1.))?;
                let shell = *b.region(b.infinite_region().unwrap())?.shells.last().unwrap();
                probes.push(shell);
            }
        }
        run(&mut k, &mut b, if outward { outside } else { inside }, key, search, &probes)?;
    }
    let mut open = create_planar_circle(&mut k, Point3::ZERO, 2.)?;
    let seed = open.faceuses().ids().next().unwrap();
    run(&mut k, &mut open, seed, "lamina-refusal", true, &[])?;
    let mut divided = create_box(&mut k, Point3::ZERO, 2., 3., 4.)?;
    let seed = divided.faceuses().ids().next().unwrap();
    run(&mut k, &mut divided, seed, "already-separated", true, &[])?;
    attached_wires(&mut k)?;
    Ok(())
}

fn attached_wires(k: &mut Kernel) -> Result<()> {
    let mut b = create_box(k, Point3::ZERO, 2., 3., 4.)?;
    let (_, seed) = collapse_region(&mut b)?;
    let current = b.region(b.infinite_region().unwrap())?.shells[0];
    let mut edges = Vec::new();
    for points in [
        [Point3::ZERO, Point3::new(0.5, 0.4, 0.3), Point3::new(1., 0.8, 0.6)],
        [Point3::new(2., 3., 4.), Point3::new(2.5, 3.4, 4.3), Point3::new(3., 3.8, 4.6)],
    ] {
        let mut anchor = b.vertices().iter().find(|(_, v)| v.point == points[0]).map(|(id, _)| id);
        for segment in points.windows(2) {
            let line = Curve::from(Line::create_line_segment(3, segment[0], segment[1], None)?);
            let id = create_wire_edge_from_curve(k, &mut b, line, Extent1d::from_min_max(0., 1.))?;
            let (start, end) = edge::start_end_vertices(&b, id)?;
            glue_vertices(k, &mut b, anchor, start, None)?;
            anchor = end;
            edges.push(id);
        }
    }
    assert_eq!(wire_edges(k, &mut b, current)?.len(), 4);
    let mut state = RegionNotifyState::new(&b);
    let (shell, region) = test_closure_split_region(k, &mut b, &mut Marks::default(), &mut state.env(), true, seed)?;
    let shell = shell.unwrap();
    let inside = wire_edges(k, &mut b, shell)?;
    let outside = wire_edges(k, &mut b, current)?;
    print!("attached-wires\t{}\t{}\t{}\t{}\t{}", b.regions().len(), b.shells().len(), inside.len(), outside.len(),
        u8::from(b.infinite_region() == region));
    for id in edges {
        print!("\t{}", u8::from(inside.contains(&id)));
    }
    println!();
    Ok(())
}

fn collapse_region(b: &mut Brep) -> Result<(FaceuseId, FaceuseId)> {
    let exterior = b.infinite_region().unwrap();
    let interior = b.regions().ids().find(|id| *id != exterior).unwrap();
    let outside = b.region(exterior)?.shells[0];
    let inside = b.region(interior)?.shells[0];
    let mut faces = b.shell(outside)?.get_faceuses()?;
    let inner = b.shell(inside)?.get_faceuses()?;
    let seeds = (faces[0], inner[0]);
    for &id in &inner {
        b.faceuse_mut(id)?.shell = Some(outside);
    }
    faces.extend(inner);
    b.shell_mut(outside)?.members = ShellMembers::Faceuses(faces);
    b.remove_shell_record(inside)?;
    b.remove_region_record(interior)?;
    b.refresh_cached_topology();
    Ok(seeds)
}

fn run(k: &mut Kernel, b: &mut Brep, seed: FaceuseId, key: &str, search: bool, probes: &[ShellId]) -> Result<()> {
    let mate = b.faceuse(seed)?.mate.unwrap();
    let mut state = RegionNotifyState::new(b);
    let (shell, region) = test_closure_split_region(k, b, &mut Marks::default(), &mut state.env(), search, seed)?;
    if let (Some(shell), Some(region)) = (shell, region) {
        let old = b.shell(b.faceuse(mate)?.shell.unwrap())?.region.unwrap();
        assert_eq!(b.faceuse(seed)?.shell, Some(shell));
        assert_eq!(b.region(region)?.shells[0], shell);
        print!("{key}\t1\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
            b.regions().len(), b.shells().len(), b.shell(shell)?.get_faceuses()?.len(),
            u8::from(b.infinite_region() == Some(region)), u8::from(b.region(region)?.is_void() != 0),
            u8::from(b.infinite_region() == Some(old)), u8::from(b.region(old)?.is_void() != 0),
            b.region(region)?.shells.len());
        for &item in probes {
            print!("\t{}", u8::from(b.shell(item)?.region == Some(region)));
        }
        println!();
    } else {
        println!("{key}\t0\t{}\t{}", b.regions().len(), b.shells().len());
    }
    Ok(())
}
