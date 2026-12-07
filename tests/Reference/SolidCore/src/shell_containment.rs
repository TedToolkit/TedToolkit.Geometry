use std::collections::BTreeSet;
use solidcore::{
    Brep, Kernel,
    boolean::api_brep::boolean,
    geom::{a_object::BooleanOperation, axis2_placement::Axis2Placement},
    math::Vec3,
    primitive::api_primitives::create_box,
    query::face::p1::calculate_shell_bounding_box,
    topology::{
        ShellId,
        brep::{enclosing::put_enclosing_shells_first, outer_shells::outer_shells, outward_solid_failure, p2::make_shell_vertex_topology},
        face::p4,
        shell::{SM_FALSE, SM_TRUE, is_inner_shell_of},
    },
};

pub(super) fn run() {
    let mut kernel = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
    let mut body = build_cavity(&mut kernel);
    let (outer, cavity, exterior) = owners(&body);
    let mut placements = vec![
        locate(&mut kernel, &mut body, cavity, Some(outer)),
        locate(&mut kernel, &mut body, cavity, None),
        locate(&mut kernel, &mut body, exterior, None),
    ];
    let mut validity = vec![f64::from(outward_solid_failure(&mut kernel, &mut body).unwrap().is_none())];

    translate_shell(&kernel, &mut body, cavity, Vec3::new(10., 0., 0.));
    placements.push(locate(&mut kernel, &mut body, cavity, Some(outer)));
    placements.push(locate(&mut kernel, &mut body, cavity, None));
    validity.push(f64::from(outward_solid_failure(&mut kernel, &mut body).unwrap().is_none()));

    let base = build_cavity(&mut kernel);
    let island = create_box(&mut kernel, Vec3::new(4.5, 4.5, 4.5), 1., 1., 1.).unwrap();
    let mut nested = boolean(&mut kernel, base, island, BooleanOperation::Union).unwrap().result;
    let (outer, _, _) = owners(&nested);
    let infinity = nested.infinite_region().unwrap();
    let void = nested.regions().iter().find(|(id, region)| *id != infinity && region.is_void == 1).unwrap().1;
    let (void_outer, island) = (void.shells[0], void.shells[1]);
    placements.push(locate(&mut kernel, &mut nested, island, Some(void_outer)));
    placements.push(locate(&mut kernel, &mut nested, island, Some(outer)));
    record_outer_shells(&mut kernel, &mut nested, outer, void_outer, island);

    let mut body = build_cavity(&mut kernel);
    let (outer, _, _) = owners(&body);
    let edge = super::topology_clearance::add_wire(&mut kernel, &mut body,
        Vec3::new(2., 2., 2.), Vec3::new(3., 2., 2.), 1e-5);
    let wire = solidcore::topology::edge::shells(&body, edge, None).unwrap()[0].unwrap();
    placements.push(locate(&mut kernel, &mut body, wire, Some(outer)));
    let (point_shell, vertex) = make_shell_vertex_topology(&mut body, None).unwrap();
    body.vertex_mut(vertex).unwrap().point = Vec3::new(15., 15., 15.);
    placements.push(locate(&mut kernel, &mut body, point_shell, Some(outer)));
    super::row("brep-shell-containment", placements);
    super::row("brep-shell-containment-validity", validity);
    enclosing_order(&mut kernel);
}

fn enclosing_order(k: &mut Kernel) {
    for moved in [false, true] {
        let mut body = build_cavity(k);
        let (outer, cavity, _) = owners(&body);
        let region = body.shell(outer).unwrap().region.unwrap();
        let (point_shell, point) = make_shell_vertex_topology(&mut body, Some(region)).unwrap();
        body.vertex_mut(point).unwrap().point = Vec3::new(2., 2., 2.);
        if moved {
            translate_shell(k, &mut body, cavity, Vec3::new(10., 0., 0.));
        }
        body.region_mut(region).unwrap().shells = vec![point_shell, outer, cavity];
        put_enclosing_shells_first(k, &mut body).unwrap();
        let originals = [point_shell, outer, cavity];
        super::row(if moved { "brep-enclosing-displaced" } else { "brep-enclosing-rotation" },
            body.region(region).unwrap().shells.iter().map(|shell| originals.iter().position(|id| id == shell).unwrap() as f64));
        if !moved {
            for id in body.edge_list().to_vec() {
                body.edge_mut(id).unwrap().tolerance = 0.02;
            }
            for id in body.vertex_list().to_vec() {
                body.vertex_mut(id).unwrap().tolerance = 0.01;
            }
            let edge = super::topology_clearance::add_wire(k, &mut body, Vec3::new(2., 3., 4.), Vec3::new(5., 6., 7.), 0.001);
            let wire = solidcore::topology::edge::shells(&body, edge, None).unwrap()[0].unwrap();
            for (label, shell, tight) in [("loose", outer, false), ("tight", outer, true), ("point", point_shell, false), ("wire", wire, false)] {
                let box_ = calculate_shell_bounding_box(k, &body, shell, tight).unwrap();
                let (a, b) = (box_.min(), box_.max());
                super::row(&format!("brep-shell-box-{label}"), [a.x, a.y, a.z, b.x, b.y, b.z]);
            }
        }
    }
}

fn record_outer_shells(k: &mut Kernel, body: &mut Brep, solid_outer: ShellId, void_outer: ShellId, island_outside: ShellId) {
    let island_side = body.shell(island_outside).unwrap().get_faceuses().unwrap()[0];
    let island_mate = body.faceuse(island_side).unwrap().mate.unwrap();
    let island_outer = body.faceuse(island_mate).unwrap().shell.unwrap();
    let outer = outer_shells(body).unwrap();
    let solid = body.shell(solid_outer).unwrap().region.unwrap();
    let void = body.shell(void_outer).unwrap().region.unwrap();
    let island = body.shell(island_outer).unwrap().region.unwrap();
    body.region_mut(solid).unwrap().shells.reverse();
    body.region_mut(void).unwrap().shells.reverse();
    super::row("brep-outer-shells", [outer.len() as f64, f64::from(outer.get(&solid) == Some(&solid_outer)),
        f64::from(outer.get(&void) == Some(&void_outer)), f64::from(outer.get(&island) == Some(&island_outer)),
        f64::from(outer_shells(body).unwrap() == outer)]);

    let expected: BTreeSet<BTreeSet<_>> = [solid_outer, void_outer, island_outer].into_iter().map(|shell|
        body.shell(shell).unwrap().get_faceuses().unwrap().iter().map(|&side|
            body.faceuse(side).unwrap().face.unwrap()).collect()).collect();
    let (record, order) = solidcore_convert::brep::to_record(k, body).unwrap();
    let actual: BTreeSet<BTreeSet<_>> = record.regions.iter().skip(1).map(|region|
        match &record.shells[region.shells[0] as usize] {
            solidcore_record::brep::Shell::Faces { faces, .. } => faces.iter().map(|side| order.faces[side.face as usize]).collect(),
            _ => panic!("expected face shell"),
        }).collect();
    super::row("brep-outer-shell-record", [f64::from(record.validate().is_ok()), f64::from(actual == expected)]);
}

fn build_cavity(k: &mut Kernel) -> Brep {
    let outer = create_box(k, Vec3::ZERO, 12., 12., 12.).unwrap();
    let inner = create_box(k, Vec3::new(4., 4., 4.), 2., 2., 2.).unwrap();
    boolean(k, outer, inner, BooleanOperation::Difference).unwrap().result
}

fn owners(body: &Brep) -> (ShellId, ShellId, ShellId) {
    let infinity = body.infinite_region().unwrap();
    let exterior = body.region(infinity).unwrap().shells[0];
    let material = body.regions().iter().find(|(id, region)| {
        *id != infinity && region.is_void == 0 && region.shells.len() > 1
    }).unwrap().1;
    (material.shells[0], material.shells[1], exterior)
}

fn locate(k: &mut Kernel, body: &mut Brep, inner: ShellId, outer: Option<ShellId>) -> f64 {
    match is_inner_shell_of(k, body, inner, outer).unwrap() {
        SM_TRUE => 2.,
        SM_FALSE => 1.,
        _ => 0.,
    }
}

fn translate_shell(k: &Kernel, body: &mut Brep, shell: ShellId, offset: Vec3) {
    let faces: Vec<_> = body.shell(shell).unwrap().get_faceuses().unwrap().iter()
        .map(|&side| body.faceuse(side).unwrap().face.unwrap()).collect();
    let mut edges = BTreeSet::new();
    let mut vertices = BTreeSet::new();
    let mut shift = Axis2Placement::default();
    shift.translate(offset);
    for f in faces {
        edges.extend(p4::edges(body, f, None, false, None).unwrap());
        vertices.extend(p4::vertices(body, f, None, false, None).unwrap());
        body.face_mut(f).unwrap().surface.as_mut().unwrap().transform(k, &shift, None).unwrap();
    }
    for edge in edges {
        body.edge_mut(edge).unwrap().curve.as_mut().unwrap().transform(k, &shift, None).unwrap();
    }
    for vertex in vertices {
        body.vertex_mut(vertex).unwrap().point += offset;
    }
}
