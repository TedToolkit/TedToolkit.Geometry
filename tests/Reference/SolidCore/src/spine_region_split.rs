mod joined_sheet_fixture;

use solidcore::{
    Brep, Kernel, Point3,
    primitive::api_primitives::{create_box, create_cylinder, create_planar_circle},
    query::brep::BrepQuery,
    topology::{BrepId, brep::{
        p2::RegionNotifyState, p9::find_infinite_region, p10::test_closure_split_region,
    }, face::p2::upward_faceuse, shell::ShellMembers},
};
use solidcore_record::brep::OrientedFace;

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

fn main() -> Result<()> {
    let mut kernel = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    for (key, mode) in [("spine-distinct", 0), ("spine-paired", 1), ("spine-separated", 2), ("spine-searched", 3)] {
        let record = if mode == 0 {
            joined_sheet_fixture::joined_sheets(&[[1., 0.], [0., 1.], [-1., 0.]], &[0, 1, 2])
        } else {
            let mut record = joined_sheet_fixture::joined_sheets(&[[1., 0.], [0., 1.]], &[0, 1]);
            record.faces.push(record.faces[0].clone());
            let solidcore_record::brep::Shell::Faces { faces, .. } = &mut record.shells[0] else { unreachable!() };
            faces.push(OrientedFace { face: 2, forward: true });
            for edge in &mut record.edges[..4] {
                let mut occurrence = edge.uses[0].clone();
                occurrence.face = 2;
                edge.uses.insert(1, occurrence);
            }
            if mode == 2 {
                record.edges[0].uses.swap(1, 2);
            }
            record
        };
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true)?;
        let edge = order.edges[0];
        let before = body.region(body.infinite_region().unwrap())?.shells[0];
        let mut notify = RegionNotifyState::new(&body);
        let result = test_closure_split_region(&mut kernel, &mut body, &mut notify.env(), mode == 3, edge)?;
        print!("{key}\t{}\t{}\t{}\t{}", result.new_regions.len(), body.shells().len(),
            body.edge(edge)?.edgeuses.len() / 2, body.shell(before)?.get_faceuses()?.len());
        for (shell, region) in result.new_shells.iter().zip(result.new_regions) {
            let shell = shell.unwrap();
            let sides = body.shell(shell)?.get_faceuses()?;
            print!("\t{}\t{}", u8::from(body.region(region)?.is_void() != 0), sides.len());
            for &face in &order.faces {
                let same = upward_faceuse(&body, face)?.unwrap();
                let opposite = body.faceuse(same)?.mate.unwrap();
                let flags = u8::from(sides.contains(&same)) + 2 * u8::from(sides.contains(&opposite));
                print!("\t{flags}");
            }
        }
        println!();
    }
    let mut sheet = create_planar_circle(&mut kernel, Point3::ZERO, 2.)?;
    let edge = sheet.edges().ids().next().unwrap();
    let mut notify = RegionNotifyState::new(&sheet);
    let result = test_closure_split_region(&mut kernel, &mut sheet, &mut notify.env(), true, edge)?;
    println!("nonspine\t{}\t{}\t{}\t2", result.new_regions.len(), sheet.shells().len(), sheet.edge(edge)?.edgeuses.len() / 2);
    exterior("exterior-sheet", &mut kernel, &mut sheet)?;
    let mut solid = create_box(&mut kernel, Point3::ZERO, 2., 3., 4.)?;
    exterior("exterior-box", &mut kernel, &mut solid)?;
    reverse_box(&mut solid)?;
    exterior("exterior-reversed", &mut kernel, &mut solid)?;
    let mut cylinder = create_cylinder(&mut kernel, Point3::ZERO, 2., 4.)?;
    exterior("exterior-cylinder", &mut kernel, &mut cylinder)?;
    Ok(())
}

fn reverse_box(body: &mut Brep) -> Result<()> {
    let shells: Vec<_> = body.shells().iter().map(|(id, shell)| (id, shell.members.clone())).collect();
    for (target, source) in [(0, 1), (1, 0)] {
        let id = shells[target].0;
        let members = shells[source].1.clone();
        if let ShellMembers::Faceuses(sides) = &members {
            for &side in sides {
                body.faceuse_mut(side)?.shell = Some(id);
            }
        }
        body.shell_mut(id)?.members = members;
    }
    Ok(())
}

fn exterior(key: &str, k: &mut Kernel, body: &mut Brep) -> Result<()> {
    let query = BrepQuery::of_brep_with_id(BrepId::from_index(0), body);
    let region = find_infinite_region(k, body, &query, None, None)?.unwrap();
    println!("{key}\t{}\t{}", u8::from(Some(region) == body.infinite_region()), body.region(region)?.shells.len());
    Ok(())
}
