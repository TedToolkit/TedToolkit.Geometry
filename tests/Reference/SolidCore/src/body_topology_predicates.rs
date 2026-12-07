use solidcore::{
    Brep, Kernel,
    math::Vec3,
    primitive::api_primitives::create_box,
    query::api_queries::{brep_is_closed_manifold, brep_is_closed_touching_solids, brep_is_manifold_solid},
    topology::{brep::p2::{is_oriented_sheet, is_sheet}, face::p1::flip_face_orientation},
};

#[path = "joined_sheet_fixture.rs"]
mod joined_sheet_fixture;

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut body_rows = Vec::new();
    let empty = Brep::new_with_infinite_region().unwrap();
    add_row(&mut kernel, &empty, &mut body_rows);
    let mut wire = Brep::new_with_infinite_region().unwrap();
    super::topology_clearance::add_wire(&mut kernel, &mut wire, Vec3::ZERO, Vec3::X, 1e-5);
    add_row(&mut kernel, &wire, &mut body_rows);
    let solid = create_box(&mut kernel, Vec3::ZERO, 2., 2., 2.).unwrap();
    add_row(&mut kernel, &solid, &mut body_rows);
    for (faces, flip) in [(1, false), (2, false), (2, true), (3, false)] {
        let rays = [[1., 0.], [0., 1.], [-1., 0.]];
        let order: Vec<_> = (0..faces as u32).collect();
        let record = joined_sheet_fixture::joined_sheets(&rays[..faces], &order);
        let (mut body, order) = solidcore_convert::brep::to_kernel(&mut kernel, &record, true).unwrap();
        if flip {
            flip_face_orientation(&mut body, order.faces[1]).unwrap();
        }
        add_row(&mut kernel, &body, &mut body_rows);
    }
    super::row("brep-topology-predicates", body_rows);

    let joined = touching_boxes();
    let most = joined.edges().iter().map(|(_, e)| e.edgeuses.len() / 2).max().unwrap();
    super::row("brep-touching-closure", [
        f64::from(brep_is_manifold_solid(&joined).unwrap()),
        f64::from(brep_is_closed_manifold(&joined).unwrap()),
        f64::from(brep_is_closed_touching_solids(&joined).unwrap()),
        most as f64,
    ]);
}

pub(super) fn touching_boxes() -> Brep {
    let mut kernel = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let left = create_box(&mut kernel, Vec3::ZERO, 1., 1., 1.).unwrap();
    let right = create_box(&mut kernel, Vec3::new(1., 1., 0.), 1., 1., 1.).unwrap();
    solidcore::boolean::api_brep::boolean(
        &mut kernel, left, right, solidcore::geom::a_object::BooleanOperation::Union,
    ).unwrap().result
}

fn add_row(k: &mut Kernel, body: &Brep, out: &mut Vec<f64>) {
    let mut closed_shells = 0;
    let mut mate_links = 0;
    for (id, shell) in body.shells().iter() {
        closed_shells += usize::from(shell.is_closed(body, id).unwrap());
        mate_links += shell.mated_shells(k, body).unwrap().len();
    }
    out.extend([
        f64::from(brep_is_manifold_solid(body).unwrap()),
        f64::from(brep_is_closed_manifold(body).unwrap()),
        f64::from(brep_is_closed_touching_solids(body).unwrap()),
        f64::from(is_sheet(k, body).unwrap()),
        f64::from(is_oriented_sheet(k, body).unwrap()),
        closed_shells as f64,
        mate_links as f64,
    ]);
}
