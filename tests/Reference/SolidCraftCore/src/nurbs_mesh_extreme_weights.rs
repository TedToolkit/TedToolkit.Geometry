use nurbs_grid_mesh::{LoopPoint, MeshOptions, NurbsSurface, mesh_trimmed};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let poles = [[1.1, 2.25, 3.3], [1.4, 4.25, 4.6], [3.2, 2.75, 4.1], [3.5, 4.75, 6.9]];
    let knots = vec![0., 0., 1., 1.];
    let options = MeshOptions {
        tolerance: 100.,
        max_lines_per_span: 4,
        min_cells: 4,
        measured_fraction: 0.75,
    };
    for (name, weights, scale) in [
        ("subnormal", [1e-310, 2e-310, 3e-310, 4e-310], 1.),
        ("large", [1e300, 2e300, 3e300, 4e300], 1.),
        ("mixed", [1e-280, 2e-280, 1e280, 1e280], 1.),
        ("overflow", [1e308; 4], 1.),
        ("min-subnormal", [f64::from_bits(1); 4], 0.0625),
        ("subnormal-refinement", [f64::from_bits(1); 4], 1.),
    ] {
        let poles = poles.map(|p| p.map(|x| x * scale));
        let ring = [([0., 0.], 0), ([1., 0.], 2), ([1., 1.], 3), ([0., 1.], 1)]
            .map(|([u, v], i)| LoopPoint { u, v, p: poles[i] })
            .to_vec();
        let surface = NurbsSurface::new(1, 1, knots.clone(), knots.clone(), 2, 2, poles.to_vec(), Some(&weights))?;
        let mesh = mesh_trimmed(&surface, std::slice::from_ref(&ring), false, &options)?;
        println!("{name}-mesh\t{}\t{}\t{}\t{}", mesh.grid[0], mesh.grid[1], mesh.triangles.len(), mesh.refined_lines);

        // The trim is displaced off the grid. These stations read only the grid row evaluator.
        let stations = [0.25, 0.5, 0.75];
        let mut vertices = Vec::new();
        let mut kinds = Vec::new();
        for (&[u, v], &point) in mesh.uvs.iter().zip(&mesh.positions) {
            if !stations.contains(&u) || !stations.contains(&v) {
                continue;
            }
            vertices.extend([u, v]);
            vertices.extend(point.map(|x| if x.is_finite() { x } else { 0. }));
            kinds.extend([u, v]);
            kinds.extend(point.map(coordinate_kind));
        }
        assert_eq!(vertices.len(), 9 * 5);
        row(&format!("{name}-vertices"), vertices);
        row(&format!("{name}-vertex-kinds"), kinds);
    }
    Ok(())
}

fn coordinate_kind(x: f64) -> f64 {
    if x.is_nan() {
        1.
    } else if x == f64::INFINITY {
        2.
    } else if x == f64::NEG_INFINITY {
        3.
    } else {
        0.
    }
}

fn row(name: &str, values: Vec<f64>) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
