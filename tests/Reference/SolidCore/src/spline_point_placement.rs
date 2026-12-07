// Build the pinned private point-placement module with its original SSI types.
pub use ssi::{Error, geom3, patch, piece, surface3};
use ssi::{Patch, shapes};
use std::error::Error as StdError;

#[allow(dead_code)]
#[path = "../../../../.reference/solidcore-legacy/crates/ssi/src/small.rs"]
mod small;

#[allow(dead_code)]
#[path = "../../../../.reference/solidcore-legacy/crates/ssi/src/invert.rs"]
mod invert;

fn main() -> Result<(), Box<dyn StdError>> {
    let ring = [[1., 0.], [1., 1.], [0., 1.], [-1., 1.], [-1., 0.],
        [-1., -1.], [0., -1.], [1., -1.], [1., 0.]];
    let cylinder = Patch {
        u_degree: 2, v_degree: 1, u_count: 9, v_count: 2,
        poles: ring.iter().flat_map(|&[x, y]| [[x,y,0.], [x,y,1.]]).collect(),
        weights: Some((0..18).map(|i| if i / 2 % 2 == 0 { 1. } else { 0.5_f64.sqrt() }).collect()),
        u_knots: vec![0.,0.,0.,1.,1.,2.,2.,3.,3.,4.,4.,4.],
        v_knots: vec![0.,0.,1.,1.],
        analytic: None,
    };
    let circle = invert::Side::with_pieces(&cylinder, 0, cylinder.bezier_pieces(0)?)?;
    for (name, seed, target) in [("knot", 0.96, 1.14), ("seam", 3.96, 0.04)] {
        let point = circle.at(target, 0.3).0;
        let result = circle.place(point, Some((seed, 0.3)));
        emit(name, result);
    }
    let plane = shapes::plane([0., 0., 0.2], [1., 0., 0.], [0., 1., 0.], [-2., 2.], [-2., 2.]);
    let side = invert::Side::with_pieces(&plane, 0, plane.bezier_pieces(0)?)?;
    emit("extension", side.place([-2.4, 0.3, 0.2], None));
    emit("off-surface", side.place([-2.4, 0.3, 0.21], Some((-2.4, 0.3))));
    Ok(())
}

fn emit(name: &str, placement: Option<(f64, f64)>) {
    if let Some((u, v)) = placement {
        println!("{name}\t1\t{u:.17e}\t{v:.17e}");
    } else {
        println!("{name}\t0");
    }
}
