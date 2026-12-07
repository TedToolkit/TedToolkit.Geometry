use solidcore::{Kernel, math::Point3, primitive::api_primitives::create_box};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let size = [6.0_f64, 8., 10.];
    for (name, selected) in [
        ("parallel", &[(0, 2, 0.6), (1, 2, 1.2), (2, 2, 0.9), (3, 2, 1.8)][..]),
        ("parallel-wide", &[(0, 2, 4.25), (1, 2, 1.2)][..]),
        ("isolated", &[(0, 0, 0.6), (4, 1, 1.4), (3, 2, 0.95)][..]),
        ("turn-and-rail", &[(0, 0, 0.9), (0, 1, 0.9), (3, 2, 1.6)][..]),
        ("ball-and-turn", &[(0, 0, 1.1), (0, 1, 1.1), (0, 2, 1.1), (3, 2, 0.65), (5, 1, 0.65)][..]),
        ("two-balls", &[(0, 0, 1.1), (0, 1, 1.1), (0, 2, 1.1), (3, 2, 1.45), (5, 1, 1.45), (6, 0, 1.45)][..]),
    ] {
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, size[0], size[1], size[2])?;
        let mut edges = Vec::new();
        let mut radii = Vec::new();
        for &(corner, axis, radius) in selected {
            let p: [f64; 3] = std::array::from_fn(|i| if i == axis { size[i] / 2. }
                else if corner & (1 << i) == 0 { 0. } else { size[i] });
            edges.push(super::ball_corners::pick(&k, &body, Point3::new(p[0], p[1], p[2]))?);
            radii.push(radius);
        }
        super::ball_corners::round_radii(&mut k, &mut body, &edges, &radii).map_err(|e| format!("Rounding {name}: {e}"))?;
        super::rounded_boxes::write_observations(name, &mut k, &mut body, size[0].hypot(size[1]).hypot(size[2]))?;
    }
    Ok(())
}
