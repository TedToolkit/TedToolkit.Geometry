use solidcore::eval::plan::{EvalCurve, EvalSurface};
use solidcore_record::Vec3;
use solidcore_tess::{FacePlan, TessPlan};

pub(super) fn run() {
    let (s, c) = 0.6_f64.sin_cos();
    let placement = [[c,s,0.,0.],[-s,c,0.,0.],[0.,0.,1.,0.],[5.,-2.,7.,1.]];
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let surfaces = vec![
        EvalSurface::nurbs([2,1], [vec![0.,0.,0.,1.,1.,1.],vec![0.,0.,1.,1.]], [3,2],
            vec![[1.,0.,0.,1.],[w,w,0.,w],[0.,1.,0.,1.],[1.,0.,2.,1.],[w,w,2.*w,w],[0.,1.,2.,1.]]),
        EvalSurface::Revolved {
            profile: EvalCurve { degree: 1, knots: vec![0.,0.,1.,1.], ctrl: vec![[2.,0.,0.,1.],[3.,0.,1.,1.]] },
            origin: solidcore::Vec3::ZERO, axis: solidcore::Vec3::Z,
            transform: [[1.,0.,0.,1.],[0.,0.,-1.,2.],[0.,1.,0.,3.]], swap: false,
        },
    ];
    let faces = (0..2).map(|i| FacePlan {
        face: i, surface: Some(i), uv: vec![[0.1,0.2],[0.7,0.4],[0.3,0.9]],
        fixed: vec![Vec3::new(1.,2.,3.)], triangles: vec![[0,1,2]], ..Default::default()
    }).collect();
    let plan = TessPlan { surfaces, faces, edges: vec![vec![Vec3::new(1.,2.,3.), Vec3::new(1.,1.,1.)]],
        edge_faces: vec![vec![0,1]] };
    for (name, current) in [("original", plan.clone()), ("moved", plan.transformed(&placement))] {
        let (mesh, refused) = current.evaluate();
        assert!(refused.is_empty());
        let xyz = |p: Vec3| [p.x,p.y,p.z];
        super::row(&format!("mesh-placement-{name}"), mesh.positions.into_iter().flat_map(xyz)
            .chain(mesh.normals.into_iter().flat_map(xyz)).chain(mesh.edges.into_iter().flatten().flat_map(xyz)));
    }
    let face = |face, triangles| FacePlan { face, uv: vec![[0.,0.];3], triangles, ..Default::default() };
    let bad = TessPlan { faces: vec![
        face(0, vec![[0,1,9]]), face(1, vec![]), face(2, vec![[2,1,0]]), face(3, vec![[0,1,2],[0,1,7]]),
        face(7, vec![[0,1,2]]),
    ], ..Default::default() };
    super::row("mesh-placement-coverage", bad.faces_with_triangles(5).into_iter().map(f64::from));
}
