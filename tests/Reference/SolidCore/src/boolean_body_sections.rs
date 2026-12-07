use std::collections::BTreeSet;
use solidcore::{Kernel, Vec3, boolean::api_brep::boolean_with_curves, geom::a_object::BooleanOperation,
    primitive::api_primitives::create_box, topology::edge::start_end_vertices};

pub(super) fn run() {
    for (label, first_size, second_origin, second_size) in [
        ("corner", [4., 5., 6.], [2., 3., 4.], [6., 4., 5.]),
        ("double-loop", [6., 6., 2.], [2., 2., -1.], [2., 2., 4.]),
        ("disjoint", [4., 5., 6.], [30., 3., 4.], [6., 4., 5.]),
    ] {
        let mut k = Kernel { fixes: solidcore::kernel::UpstreamFixes::all(), ..Kernel::default() };
        let first = create_box(&mut k, Vec3::ZERO, first_size[0], first_size[1], first_size[2]).unwrap();
        let [x, y, z] = second_origin;
        let second = create_box(&mut k, Vec3::new(x, y, z), second_size[0], second_size[1], second_size[2]).unwrap();
        let result = boolean_with_curves(&mut k, first, second, BooleanOperation::ImprintClassify).unwrap();
        let body = &result.outcome.result;
        let other = result.outcome.other.as_ref().unwrap();
        let mut vertices = BTreeSet::new();
        let mut lines: Vec<_> = result.intersection_edges.iter().map(|&edge| {
            let (a, b) = start_end_vertices(body, edge).unwrap();
            let (a, b) = (a.unwrap(), b.unwrap());
            vertices.extend([a, b]);
            let mut ends = [a, b].map(|id| {
                let p = body.vertex(id).unwrap().point;
                [p.x, p.y, p.z]
            });
            ends.sort_by(cmp_vec);
            let [[x0, y0, z0], [x1, y1, z1]] = ends;
            [x0, y0, z0, x1, y1, z1]
        }).collect();
        lines.sort_by(|a,b| cmp_vec(a,b));
        super::row(&format!("body-face-sections-{label}"), [lines.len() as f64, vertices.len() as f64].into_iter().chain(lines.into_iter().flatten()));
        super::row(&format!("body-face-imprint-{label}"), [body, other].into_iter().flat_map(|imprint|
            [imprint.face_list().len() as f64, imprint.edge_list().len() as f64, imprint.vertex_list().len() as f64]));
    }
}

fn cmp_vec<const N: usize>(a: &[f64; N], b: &[f64; N]) -> std::cmp::Ordering {
    a.iter().zip(b).map(|(x, y)| x.total_cmp(y)).find(|cmp| cmp.is_ne()).unwrap_or(std::cmp::Ordering::Equal)
}
