use nurbs_grid_mesh::{grid_lines, mesh_trimmed, Dir, LoopPoint, MeshOptions, NurbsSurface};

pub(super) fn run() {
    let bumpy = bumpy_patch();
    for (name, dir, tol, step, cap) in [
        ("bumpy-u", Dir::U, 0.01, f64::INFINITY, 64),
        ("bumpy-v", Dir::V, 0.01, f64::INFINITY, 64),
        ("capped-u", Dir::U, 0.0001, f64::INFINITY, 3),
        ("stepped-v", Dir::V, 10., 0.04, 64),
    ] {
        let grid = grid_lines(&bumpy, dir, tol, step, cap).unwrap();
        super::row(&format!("nurbs-grid-{name}"), [grid.capped_spans as f64].into_iter().chain(grid.lines));
    }
    let cylinder = quarter_cylinder();
    let saddle = NurbsSurface::new(1, 1, knots(2, 1), knots(2, 1), 2, 2,
        vec![[0.,0.,0.],[0.,1.,0.],[1.,0.,0.],[1.,1.,1.]], None).unwrap();
    for (name, surface, tol, cells, cap, fraction, min, max) in [
        ("rational", &cylinder, 0.025, 4, 2, 0.75, [0.,0.], [1.,1.]),
        ("twist", &saddle, 0.04, 2, 64, 0.75, [0.,0.], [1.,1.]),
        ("window", &bumpy, 0.08, 8, 64, 0.75, [0.19,0.24], [0.71,0.78]),
    ] {
        let ring = [min, [max[0], min[1]], max, [min[0], max[1]]].map(|[u,v]|
            LoopPoint { u, v, p: surface.evaluate(u, v).unwrap().point }).to_vec();
        let opts = MeshOptions { tolerance: tol, max_lines_per_span: cap, min_cells: cells, measured_fraction: fraction };
        let mesh = mesh_trimmed(surface, &[ring], false, &opts).unwrap();
        super::row(&format!("nurbs-grid-{name}"), [mesh.grid[0] as f64, mesh.grid[1] as f64,
            mesh.capped_spans as f64, mesh.refined_lines as f64]);
    }
}

pub(super) fn knots(n: usize, degree: usize) -> Vec<f64> {
    let inner = n - degree;
    [vec![0.; degree], (0..=inner).map(|i| i as f64 / inner as f64).collect(), vec![1.; degree]].concat()
}

pub(super) fn bumpy_patch() -> NurbsSurface {
    let poles = (0..12).flat_map(|i| (0..12).map(move |j| {
        let (x, y) = (f64::from(i), f64::from(j));
        [10. * x / 11., 10. * y / 11., 2. * (x * 1.3).sin() * (y * 0.9).cos()]
    })).collect();
    NurbsSurface::new(3, 3, knots(12, 3), knots(12, 3), 12, 12, poles, None).unwrap()
}

pub(super) fn quarter_cylinder() -> NurbsSurface {
    let poles = [[5.,0.],[5.,5.],[0.,5.]].into_iter().flat_map(|[x,y]| [[x,y,0.],[x,y,10.]]).collect();
    let w = std::f64::consts::FRAC_1_SQRT_2;
    NurbsSurface::new(2, 1, knots(3, 2), knots(2, 1), 3, 2, poles, Some(&[1.,1.,w,w,1.,1.])).unwrap()
}
