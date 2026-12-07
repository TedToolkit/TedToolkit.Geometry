use solidcore::{Kernel, math::Point3, primitive::api_primitives::create_box};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    for (name, selected) in [
        ("turn", &[(0, 0), (0, 1)][..]),
        ("tripod", &[(0, 0), (0, 1), (0, 2)][..]),
        ("zigzag", &[(0, 2), (4, 0), (5, 1)][..]),
        ("collar", &[(0, 0), (0, 1), (1, 1), (2, 0)][..]),
        ("two-balls", &[(0, 0), (0, 1), (0, 2), (1, 1), (1, 2)][..]),
        ("opposite-mitres", &[(0, 0), (0, 1), (1, 2)][..]),
    ] {
        let size = [if name == "opposite-mitres" { 2.0_f64 } else { 6. }, 8., 10.];
        let mut k = Kernel::default();
        let mut body = create_box(&mut k, Point3::ZERO, size[0], size[1], size[2])?;
        let mut edges = Vec::new();
        for &(corner, axis) in selected {
            let p: [f64; 3] = std::array::from_fn(|i| if i == axis { size[i] / 2. }
                else if corner & (1 << i) == 0 { 0. } else { size[i] });
            edges.push(super::ball_corners::pick(&k, &body, Point3::new(p[0], p[1], p[2]))?);
        }
        super::ball_corners::round(&mut k, &mut body, &edges, 1.25).map_err(|e| format!("Rounding {name}: {e}"))?;
        super::rounded_boxes::write_observations(name, &mut k, &mut body, size[0].hypot(size[1]).hypot(size[2]))?;
    }
    Ok(())
}
