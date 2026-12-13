use serde_json::json;
use solidcore_record::{
    brep::{Brep, Curve, Edge, Region, Shell, Surface, VERSION, Vertex, envelope},
    native::{self, Runtime, Saved},
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let intersection = Curve::SurfaceIntersection {
        surfaces: [
            Box::new(Surface::Plane {
                origin: [0.; 3],
                u_axis: [1., 0., 0.],
                v_axis: [0., 1., 0.],
            }),
            Box::new(Surface::Plane {
                origin: [0.; 3],
                u_axis: [1., 0., 0.],
                v_axis: [0., 0., 1.],
            }),
        ],
        leader: Box::new(Curve::Polyline {
            points: vec![[0.; 3], [1., 0., 0.]],
        }),
        tolerance: 1e-7,
    };
    let saved = Saved {
        solid: Brep {
            version: VERSION,
            tolerance: 1e-7,
            regions: vec![Region { shells: vec![0], void: false }],
            shells: vec![Shell::Wire { edges: vec![0] }],
            faces: vec![],
            edges: vec![Edge {
                curve: intersection,
                nurbs: None,
                interval: [0., 1.],
                vertices: [0, 1],
                tolerance: 1e-7,
                uses: vec![],
            }],
            vertices: [[0.; 3], [1., 0., 0.]]
                .map(|point| Vertex { point, tolerance: 1e-7 })
                .to_vec(),
        },
        metadata: envelope::Metadata {
            version: envelope::VERSION,
            color: None,
            paint: None,
            boundaries: None,
            face_sources: None,
            history: None,
            preserve_boundaries: false,
        },
        runtime: Runtime { size: 0., coarse_missing: None },
    };
    let bytes = native::encode(&saved)?;
    let replay = native::decode(&bytes)?;
    assert_eq!(native::encode(&replay)?, bytes);
    let curve = solidcore_convert::curve(replay.solid.edges[0].parameters())?;
    let at = solidcore::eval::CurveEval::new(&curve)?.point(0.5).ok_or("intersection point")?;
    println!("{}", json!({
        "observations": { "intersection": [at.x, at.y, at.z] },
        "records": { "intersection-body": replay.solid }
    }));
    Ok(())
}
