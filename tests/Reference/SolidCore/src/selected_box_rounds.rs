use solidcore::{Kernel, math::Point3, primitive::api_primitives::create_box};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let sides = [6.0_f64, 8., 10.];
    for (name, direction, mask, radius) in [
        ("single", 2, 1, 0.75),
        ("adjacent", 2, 3, 1.25),
        ("opposite", 2, 5, 1.75),
        ("four", 0, 15, 1.25),
        ("wide", 1, 1, 4.),
    ] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, sides[0], sides[1], sides[2])?;
        let u = (direction + 1) % 3;
        let v = (direction + 2) % 3;
        let mut edges = Vec::new();
        for (index, (right, top)) in [(false, false), (true, false), (true, true), (false, true)].into_iter().enumerate() {
            if mask & (1 << index) == 0 {
                continue;
            }
            let mut point = [0.; 3];
            point[direction] = 0.5 * sides[direction];
            point[u] = if right { sides[u] } else { 0. };
            point[v] = if top { sides[v] } else { 0. };
            edges.push(super::ball_corners::pick(&k, &body, Point3::new(point[0], point[1], point[2]))?);
        }
        super::ball_corners::round(&mut k, &mut body, &edges, radius).map_err(|error| format!("Rounding {name}: {error}"))?;
        super::rounded_boxes::write_observations(name, &mut k, &mut body, sides[0].hypot(sides[1]).hypot(sides[2]))?;
    }
    Ok(())
}
