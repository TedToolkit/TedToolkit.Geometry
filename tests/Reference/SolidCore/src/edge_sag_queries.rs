use solidcore::{Vec3, eval::{Curve, Frame, query::{Edge, Query, Record}}};
use std::{error::Error, f64::consts::TAU};

pub fn run() -> Result<(), Box<dyn Error>> {
    let line = Curve::Line { start: [0.0, 1.0, 0.0], end: [6.0, 1.0, 0.0] };
    let circle = Curve::Circle { frame: Frame { origin: [0.0; 3],
        x_axis: [1.0, 0.0, 0.0], y_axis: [0.0, 1.0, 0.0] }, radius: 2.0 };
    let rational = Curve::RationalSpline {
        knots: vec![2.0, 2.0, 2.0, 5.0, 5.0, 5.0],
        homogeneous: vec![[0.0, -1.0, 0.0, 1.0], [0.8, 1.2, 0.4, 0.4], [4.0, 0.0, 1.0, 1.0]],
    };
    for (name, curve, interval, sag, point) in [
        ("trimmed-line", line.clone(), [0.2, 0.8], 0.0, Vec3::new(3.0, 1.0, 2.0)),
        ("line-endpoint", line, [0.2, 0.8], 0.2, Vec3::new(6.0, 1.0, 0.0)),
        ("full-circle", circle.clone(), [0.0, TAU], 0.1, Vec3::new(3.0, 0.0, 4.0)),
        ("trimmed-circle", circle, [0.2, 1.5], 0.005, Vec3::new(2.0, 3.0, 0.0)),
        ("rational", rational, [2.4, 4.7], 0.025, Vec3::new(1.5, 1.2, 2.0)),
    ] {
        let query = Query::new(Record { edges: vec![Edge { curve: Some(curve), interval, faces: Vec::new() }], faces: Vec::new() });
        let samples = query.edge_points(0, sag).ok_or("edge samples unavailable")?;
        let distance = query.edge_distance(0, point, sag).ok_or("edge distance unavailable")?;
        print!("{name}\t{}\t{distance:.17}", samples.len());
        for (parameter, point) in samples {
            print!("\t{parameter:.17}\t{:.17}\t{:.17}\t{:.17}", point.x, point.y, point.z);
        }
        println!();
    }
    Ok(())
}
