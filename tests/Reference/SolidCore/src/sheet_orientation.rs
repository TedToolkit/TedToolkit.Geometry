use solidcore::{Brep, Kernel, Vec3};
use solidcore::primitive::api_primitives::{create_box, create_plane};
use solidcore::query::api_queries::face_normal_at_edge;
use solidcore::topology::{FaceId, brep::{sheet::{turn_over_sheet, turn_over_shell}, validation::{check_brep, CheckLevel}},
    face::{p1::turn_over, p2::{loops, upward_faceuse, uv_domain}}};
use solidcore_ops::body::Body;

pub(super) fn run() {
    let mut k = Kernel::default();
    let mut sheet = create_plane(&mut k, Vec3::ZERO, 3., 2.).unwrap();
    let face = sheet.face_list()[0];
    let source = state(&k, &mut sheet, face);
    let edges = sheet.edge_list().to_vec();
    let primary = upward_faceuse(&sheet, face).unwrap().unwrap();
    turn_over_sheet(&k, &mut sheet).unwrap();
    let turned = state(&k, &mut sheet, face);
    let same_edges = edges == sheet.edge_list();
    let mate = upward_faceuse(&sheet, face).unwrap().unwrap();
    let current_valid = check_brep(&mut k, &mut sheet, CheckLevel::Level2).unwrap().is_valid();
    super::row("sheet-turn-rectangle", [source.0.dot(turned.0), difference(turned.1, [source.1[1], source.1[0], source.1[3], source.1[2]]),
        f64::from(same_edges), f64::from(current_valid), f64::from(primary != mate)]);

    turn_over(&k, &mut sheet, face).unwrap();
    sheet.refresh_cached_topology();
    let restored = state(&k, &mut sheet, face);
    let shell = sheet.faceuse(primary).unwrap().shell.unwrap();
    turn_over_shell(&k, &mut sheet, shell).unwrap();
    let shell_turned = state(&k, &mut sheet, face);
    super::row("sheet-turn-single-and-shell", [source.0.dot(restored.0), difference(source.1, restored.1),
        source.0.dot(shell_turned.0), f64::from(upward_faceuse(&sheet, face).unwrap().unwrap() == mate)]);

    let portable_body = Body::from_kernel(sheet);
    let (_, before) = portable_body.to_record().unwrap();
    let converted = portable_body.turn_over(&before).unwrap();
    let mapping = before.edges.iter().zip(&converted.edges).all(|(old, &new)| *old == converted.order.edges[new as usize]);
    super::row("sheet-turn-record", [f64::from(converted.record.validate().is_ok()), f64::from(mapping), converted.edges.len() as f64]);

    let mut solid = create_box(&mut k, Vec3::ZERO, 1., 2., 3.).unwrap();
    let face = solid.face_list()[0];
    let first_use = upward_faceuse(&solid, face).unwrap().unwrap();
    let shell = solid.faceuse(first_use).unwrap().shell.unwrap();
    super::row("sheet-turn-refusals", [f64::from(turn_over_sheet(&k, &mut solid).is_err()),
        f64::from(turn_over_shell(&k, &mut solid, shell).is_err()), f64::from(turn_over(&k, &mut solid, face).is_err()),
        f64::from(upward_faceuse(&solid, face).unwrap().unwrap() == first_use)]);
}

fn state(k: &Kernel, b: &mut Brep, face: FaceId) -> (Vec3, [f64; 4]) {
    let up = upward_faceuse(b, face).unwrap().unwrap();
    let lp = loops(b, face, false, None).unwrap()[0];
    let edge = b.loop_(lp).unwrap().edges[0].edge;
    let n = face_normal_at_edge(k, b, edge, face, up).unwrap().normal.value;
    let d = uv_domain(b, face).unwrap();
    (n, [d.min().x, d.min().y, d.max().x, d.max().y])
}

fn difference(a: [f64; 4], b: [f64; 4]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0., f64::max)
}
