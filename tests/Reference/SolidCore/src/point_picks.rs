//! Replays SolidCore's point-pick rule on shared, portable B-rep geometry.

use solidcore::{
    Brep, Kernel, Point3,
    primitive::api_primitives::{create_box, create_cylinder},
};
use solidcore_convert::brep::to_record;
use solidcore_ops::{Body, pick::{self, Miss, Picked}};

pub(crate) fn main() {
    let mut kernel = Kernel::default();
    let cube = create_box(&mut kernel, Point3::ZERO, 10., 20., 30.).unwrap();
    let mut custom = create_box(&mut kernel, Point3::ZERO, 10., 20., 30.).unwrap();
    custom.set_tolerance(0.001);
    let cylinder = create_cylinder(&mut kernel, Point3::ZERO, 3., 7.).unwrap();
    capture(&mut kernel, "box", cube);
    capture(&mut kernel, "custom", custom);
    capture(&mut kernel, "cylinder", cylinder);
}

fn capture(k: &mut Kernel, name: &str, mut b: Brep) {
    let (record, order) = to_record(k, &mut b).unwrap();
    let edge_ids = order.record_edges();
    let vertex_ids = order.record_vertices();
    let edges: Vec<_> = b.edge_list().iter().map(|id| edge_ids[id]).collect();
    let vertices: Vec<_> = b.vertex_list().iter().map(|id| vertex_ids[id]).collect();
    let body = Body::from_kernel(b);
    println!("{name}\t{}", serde_json::to_string(&record).unwrap());

    let (edge_picks, vertex_picks, faces): (&[(_, &[[f64; 3]], f64)], &[(_, &[[f64; 3]], f64)], &[(_, [f64; 3], f64)]) =
        match name {
            "box" => (
                &[
                    ("edges-repeat", &[[5., 0., 0.], [5., 0., 0.]], 0.1),
                    ("edges-ambiguous", &[[5., 0., 0.], [10., 20., 30.]], 0.1),
                    ("edges-miss", &[[5., 0., 0.], [5., -5., 0.]], 1.),
                    ("edge-exact-reach", &[[5., -5., 0.]], 5.),
                    ("edge-tight-pair", &[[0.01, 0.01008, 0.]], 0.02),
                    ("edges-empty", &[], 0.1),
                ],
                &[
                    ("vertices-corners", &[[10., 20., 30.], [0., 0., 0.]], 0.1),
                    ("vertices-ambiguous", &[[0., 0., 0.], [5., 0., 0.]], 6.),
                    ("vertices-miss", &[[5., 0., 0.]], 1.),
                    ("vertex-tight-pair", &[[5.00003, 0., 0.]], 6.),
                ],
                &[
                    ("face-interior", [4., 12., 30.], 0.01),
                    ("face-within", [4., 12., 30.005], 0.01),
                    ("face-outside", [4., 12., 30.02], 0.01),
                    ("face-just-outside", [4., 12., 30.010001], 0.01),
                    ("face-on-edge", [0., 12., 30.], 0.01),
                    ("face-on-vertex", [10., 20., 30.], 0.01),
                    ("face-in-solid", [4., 12., 15.], 0.01),
                ],
            ),
            "custom" => (
                &[
                    ("custom-edge-ambiguity", &[[0.01, 0.01008, 0.]], 0.02),
                    ("custom-edge-one-reached", &[[0.01, 0.01008, 0.]], 0.01005),
                ],
                &[
                    ("custom-vertex-ambiguity", &[[5.00003, 0., 0.]], 6.),
                    ("custom-vertex-outside-ambiguity", &[[5.0006, 0., 0.]], 6.),
                ],
                &[],
            ),
            "cylinder" => (
                &[("cylinder-rim", &[[0., 3., 7.]], 0.01)],
                &[],
                &[
                    ("cylinder-face", [0., 3., 2.5], 0.01),
                    ("cylinder-rim-face", [0., 3., 7.], 0.01),
                    ("cylinder-cap", [0.5, 0.5, 7.], 0.01),
                ],
            ),
            _ => unreachable!(),
        };
    for (key, positions, reach) in edge_picks {
        row(key, pick::edges(&body, positions, *reach).unwrap(), &edges);
    }
    for (key, positions, reach) in vertex_picks {
        row(key, pick::vertices(&body, positions, *reach).unwrap(), &vertices);
    }
    for (key, point, reach) in faces {
        let face = body.face_at(&order, *point, *reach).unwrap();
        println!("{key}\t{}", face.map_or(-1, |index| index as isize));
    }
    if name == "box" {
        for reach in [0., -1., f64::NAN, f64::INFINITY, pick::MAX_TOLERANCE] {
            assert!(pick::edges(&body, &[[0.; 3]], reach).is_err());
            assert!(pick::vertices(&body, &[[0.; 3]], reach).is_err());
        }
        assert!(pick::edges(&body, &[[f64::NAN, 0., 0.]], 0.1).is_err());
        assert!(pick::vertices(&body, &[[0., f64::INFINITY, 0.]], 0.1).is_err());
        assert!(body.face_at(&order, [f64::NAN, 0., 0.], 0.1).is_err());
        println!("invalid-picks\t1");
    }
}

fn row(key: &str, picked: Picked, canonical: &[u32]) {
    match picked {
        Ok(picks) => {
            print!("{key}\t0");
            for pick in picks { print!("\t{}", canonical[pick]); }
            println!();
        }
        Err(Miss::None(point)) => println!("{key}\t1\t{point}"),
        Err(Miss::Ambiguous(point)) => println!("{key}\t2\t{point}"),
    }
}
