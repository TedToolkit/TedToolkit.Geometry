//! Records the mesh result and the cell named by open trim chains.

use nurbs_grid_mesh::{LoopPoint, MeshError, MeshOptions, NurbsSurface, mesh_trimmed};

pub(super) fn run() -> Result<(), Box<dyn std::error::Error>> {
    let knots = vec![0., 0., 1., 1.];
    let surface = NurbsSurface::new(1, 1, knots.clone(), knots, 2, 2,
        vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]], None)?;
    let ring = |points: &[[f64; 2]]| points.iter().map(|&[u, v]| LoopPoint { u, v, p: [u, v, 0.] }).collect::<Vec<_>>();
    let square = ring(&[[0., 0.], [1., 0.], [1., 1.], [0., 1.]]);
    let inner = ring(&[[0.125, 0.125], [0.75, 0.125], [0.75, 0.75], [0.125, 0.75]]);
    for (name, loops, tolerance) in [
        ("valid", vec![square.clone()], 0.01),
        ("empty", vec![], 0.01),
        ("short", vec![ring(&[[0., 0.], [1., 1.]])], 0.01),
        ("nonfinite", vec![ring(&[[0., 0.], [1., 0.], [f64::NAN, 1.]])], 0.01),
        ("tolerance", vec![square.clone()], f64::INFINITY),
        ("collapsed-hole", vec![square.clone(), ring(&[[0.3, 0.4]; 4])], 0.01),
        ("overlap", vec![square, inner.clone(), inner], 0.01),
    ] {
        let observation = match mesh_trimmed(&surface, &loops, false, &MeshOptions::new(tolerance)) {
            Ok(mesh) => [0., mesh.grid[0] as f64, mesh.grid[1] as f64, mesh.triangles.len() as f64],
            Err(MeshError::BadOptions(_)) => [1., 0., 0., 0.],
            Err(MeshError::NoLoops) => [2., 0., 0., 0.],
            Err(MeshError::LoopInsideCell) => [3., 0., 0., 0.],
            Err(MeshError::OpenCell { i, j }) => [4., i as f64, j as f64, 0.],
            Err(other) => return Err(other.into()),
        };
        let [kind, u, v, triangles] = observation;
        println!("{name}\t{kind}\t{u}\t{v}\t{triangles}");
    }
    Ok(())
}
