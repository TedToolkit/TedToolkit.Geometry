use solidcore::{
    Brep, Kernel, Point3, Result,
    geom::a_object::BooleanOperation,
    mass::enclosure::VolumeSign,
    primitive::api_primitives::{create_box, create_cylinder, create_planar_circle},
    topology::{VertexId, brep::{
        p1, p2::{ArenaNotifyState, copy_source_ref},
        p3::{DeleteFaceOptions, copy_vertices, delete_face, edit_brep, new_brep},
        p9::make_shell_vertex,
        validation::soundness,
    }, face, shell::ShellMembers, topology_traverser::{closure_traversal_from_both_sides, has_lamina_edge}, vertex},
};

pub(super) fn run() -> Result<()> {
    let mut kernel = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let mut source = create_box(&mut kernel, Point3::ZERO, 2., 3., 4.)?;
    let corner = p1::vertices(&source, None)?.into_iter()
        .find(|&id| vertex::point(&source, id).unwrap() == Point3::ZERO).unwrap();
    let mut input_state = ArenaNotifyState::new(&source);
    let (_, isolated) = make_shell_vertex(&mut source, None, Point3::new(-3., 1., 2.), &mut input_state.env(None))?;

    let mut points = new_brep(&mut kernel, 1e-5, 1e-5)?;
    points.set_tolerance(source.tolerance());
    copy_and_emit(&mut kernel, &source, &[isolated, corner, isolated], &mut points, "points")?;
    let mut destination = create_box(&mut kernel, Point3::new(10., 0., 0.), 2., 3., 4.)?;
    copy_and_emit(&mut kernel, &source, &[corner, isolated], &mut destination, "append")?;
    copy_and_emit(&mut kernel, &source, &[], &mut destination, "empty-selection")?;

    let mut box_body = create_box(&mut kernel, Point3::ZERO, 2., 3., 4.)?;
    closure("closed-box", &box_body)?;
    sound("sound-box", &mut kernel, &mut box_body)?;
    let mut reversed = create_box(&mut kernel, Point3::ZERO, 2., 3., 4.)?;
    // Swap shell memberships while keeping the face and loop primary references intact.
    let shells: Vec<_> = reversed.shells().iter().map(|(id, shell)| (id, shell.members.clone())).collect();
    for (target, source) in [(0, 1), (1, 0)] {
        let id = shells[target].0;
        let members = shells[source].1.clone();
        if let ShellMembers::Faceuses(sides) = &members {
            for &side in sides {
                reversed.faceuse_mut(side)?.shell = Some(id);
            }
        }
        reversed.shell_mut(id)?.members = members;
    }
    sound("sound-reversed", &mut kernel, &mut reversed)?;
    let face_to_remove = p1::faces(&box_body, None)?[0];
    edit_brep(&mut kernel, &mut box_body, |k, b, scope| {
        delete_face(k, b, scope.env, &mut scope.marks, face_to_remove,
            DeleteFaceOptions { delete_edges_vertices: true, ..DeleteFaceOptions::default() })
    })?;
    closure("open-box", &box_body)?;
    sound("sound-open", &mut kernel, &mut box_body)?;

    let disk = create_planar_circle(&mut kernel, Point3::ZERO, 2.)?;
    closure("disk", &disk)?;
    let mut cylinder = create_cylinder(&mut kernel, Point3::ZERO, 2., 3.)?;
    closure("cylinder", &cylinder)?;
    sound("sound-cylinder", &mut kernel, &mut cylinder)?;
    let left = create_box(&mut kernel, Point3::ZERO, 1., 1., 1.)?;
    let right = create_box(&mut kernel, Point3::new(1., 1., 0.), 1., 1., 1.)?;
    let touching = solidcore::boolean::api_brep::boolean(&mut kernel, left, right, BooleanOperation::Union)?.result;
    closure("edge-touching-boxes", &touching)?;
    Ok(())
}

fn copy_and_emit(k: &mut Kernel, source: &Brep, selection: &[VertexId], target: &mut Brep, key: &str) -> Result<()> {
    let mut state = ArenaNotifyState::new(target);
    let copies = copy_vertices(k, source, selection, target, &mut state.env(None), &copy_source_ref)?;
    print!("{key}\t{}\t{}\t{}\t{}\t{}", p1::vertices(target, None)?.len(), p1::edges(target, None)?.len(),
        p1::faces(target, None)?.len(), target.regions().len(), copies.len());
    for id in copies {
        let point = vertex::point(target, id)?;
        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", point.x, point.y, point.z, vertex::tolerance(target, id)?);
    }
    println!();
    Ok(())
}

fn closure(key: &str, b: &Brep) -> Result<()> {
    let faces = p1::faces(b, None)?;
    let mut free = 0;
    let mut closed = 0;
    for &f in &faces {
        free += u32::from(has_lamina_edge(b, f)?);
        let (first, second) = face::p2::faceuses(b, f)?;
        closed += u32::from(closure_traversal_from_both_sides(b, first.unwrap())?);
        closed += u32::from(closure_traversal_from_both_sides(b, second.unwrap())?);
    }
    println!("{key}\t{}\t{free}\t{closed}", faces.len());
    Ok(())
}

fn sound(key: &str, k: &mut Kernel, b: &mut Brep) -> Result<()> {
    let result = soundness(k, b)?;
    let sign = match result.volume {
        Some(VolumeSign::Positive(_)) => 1,
        Some(VolumeSign::Negative(_)) => -1,
        Some(VolumeSign::Undecided(_)) => 0,
        None => 2,
    };
    println!("{key}\t{}\t{}\t{sign}\t{}", u8::from(result.check.is_valid()), u8::from(result.manifold), u8::from(super::is_sound(&result)));
    Ok(())
}
