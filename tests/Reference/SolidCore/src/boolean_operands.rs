use solidcore::{Brep, Kernel, Vec3, boolean::operand_tolerances::matched_tolerances, primitive::api_primitives::create_box};

pub(super) fn run() {
    for (key, coarse_zone, fine_zone, swapped, broken) in [
        ("short-edge", 0.005, 0.000125, false, false),
        ("fine-zone", 0.005, 0.0008, true, false),
        ("below-floor", 0.0002, 0.000125, false, false),
        ("relative-floor", 0.005, 0.000125, false, false),
        ("invalid-trial", 0.005, 0.000125, false, true),
    ] {
        let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
        let mut coarse = create_box(&mut k, Vec3::ZERO, 20., 20., 5.).unwrap();
        let mut fine = create_box(&mut k, Vec3::new(1., 1., 3.), 0.003, 3., 4.).unwrap();
        set_zones(&mut coarse, coarse_zone);
        set_zones(&mut fine, fine_zone);
        let v = coarse.vertex_list()[0];
        let e = coarse.edge_list()[0];
        let (vertex, edge) = match key {
            "short-edge" => (0.000373, 0.000372),
            "below-floor" | "relative-floor" => (0.00005, 0.00003),
            _ => (0.001, 0.001),
        };
        coarse.vertex_mut(v).unwrap().tolerance = vertex;
        coarse.edge_mut(e).unwrap().tolerance = edge;
        if broken {
            let other = coarse.vertex_list()[1];
            coarse.vertex_mut(v).unwrap().point = coarse.vertex(other).unwrap().point;
        }
        if swapped {
            matched_tolerances(&mut k, &mut fine, &mut coarse).unwrap();
        } else {
            matched_tolerances(&mut k, &mut coarse, &mut fine).unwrap();
        }
        super::row(&format!("brep-operand-tolerance-{key}"), [coarse.tolerance(), fine.tolerance(),
            coarse.vertex(v).unwrap().tolerance, coarse.edge(e).unwrap().tolerance,
            coarse.vertices().iter().map(|(_, v)| v.tolerance).fold(0., f64::max),
            coarse.edges().iter().map(|(_, e)| e.tolerance).fold(0., f64::max)]);
    }
}

fn set_zones(body: &mut Brep, zone: f64) {
    body.set_tolerance(zone);
    for id in body.vertex_list().to_vec() {
        body.vertex_mut(id).unwrap().tolerance = zone;
    }
    for id in body.edge_list().to_vec() {
        body.edge_mut(id).unwrap().tolerance = zone;
    }
    for id in body.face_list().to_vec() {
        body.face_mut(id).unwrap().tolerance = zone;
    }
}
