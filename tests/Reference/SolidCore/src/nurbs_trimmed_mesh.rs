use std::collections::BTreeMap;
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};
use nurbs_grid_mesh::{deviation, mesh_trimmed, LoopPoint, MeshOptions, NurbsSurface, TrimmedMesh};
use super::nurbs_mesh_grids::{bumpy_patch, knots, quarter_cylinder};

pub(super) fn run() {
    let plane = NurbsSurface::new(1, 1, knots(2,1), knots(2,1), 2, 2,
        vec![[0.,0.,0.],[0.,10.,0.],[10.,0.,0.],[10.,10.,0.]], None).unwrap();
    let square = [[0.1,0.1],[0.9,0.1],[0.9,0.9],[0.1,0.9]].map(|uv| on(&plane, uv)).to_vec();
    let hole = circle(&plane, [0.5,0.5], 0.2, 100, false);
    let tiny = circle(&plane, [0.53,0.47], 0.001, 12, false);
    let reflex = [[0.,1.],[0.,0.],[0.1,0.],[1.,0.],[1.,0.09],[0.1,0.09],[0.1,1.]]
        .map(|uv| on(&plane, uv)).to_vec();
    observe("disk", &plane, &[circle(&plane, [0.5,0.5], 0.3, 200, false)], false, 0.01);
    observe("hole", &plane, &[square.clone(), hole.clone()], false, 0.01);
    observe("reverse", &plane, &[square.clone(), hole], true, 0.01);
    observe("tiny", &plane, &[tiny, square], false, 0.01);
    observe("reflex", &plane, &[reflex], false, 0.01);

    let cylinder = quarter_cylinder();
    let rim = (0..=64).map(|i| on(&cylinder, [f64::from(i)/64.,0.]))
        .chain((0..=64).rev().map(|i| on(&cylinder, [f64::from(i)/64.,1.]))).collect();
    observe("cylinder", &cylinder, &[rim], false, 0.005);

    let torus = quarter_torus();
    let torus_hole = circle(&torus, [0.47,0.41], 0.35, 24, true);
    observe("torus", &torus, &[domain(&torus, 32), torus_hole], false, 0.05);
    let dome = dome();
    observe("pole", &dome, &[domain(&dome, 60)], false, 0.04);

    let bumpy = bumpy_patch();
    for (i, [u,v]) in [[0.2,0.7],[0.55,0.31],[0.9,0.12]].into_iter().enumerate() {
        let pos = bumpy.evaluate(u,v).unwrap().point;
        let uv = bumpy.project(pos,[u+0.03,v-0.03],1e-9).unwrap().unwrap();
        let seed = bumpy.seed_near(pos).unwrap();
        super::row(&format!("nurbs-foot-{i}"), uv.into_iter().chain(seed));
    }
    let skew = NurbsSurface::new(1,1,knots(2,1),knots(2,1),2,2,
        vec![[0.,0.,0.],[1.,1.,0.],[1.,0.,0.],[2.,1.,0.]], None).unwrap();
    let (uv, distance) = skew.foot_near([0.3,0.9,0.2],[0.5,0.5]).unwrap();
    super::row("nurbs-foot-side", uv.into_iter().chain([distance]));
    let lifted = TrimmedMesh {
        positions: vec![[1.,1.,0.02],[8.,1.,0.02],[1.,8.,0.02],[1.,1.,0.08],[8.,1.,0.08],[1.,8.,0.08]],
        uvs: vec![[0.1,0.1],[0.8,0.1],[0.1,0.8],[0.1,0.1],[0.8,0.1],[0.1,0.8]],
        triangles: vec![[0,1,2],[3,4,5]], grid: [0,0],
        capped_spans: 0, refined_lines: 0, dropped_degenerate: 0,
    };
    let d = deviation(&plane, &lifted, 0.04).unwrap();
    super::row("nurbs-deviation-lifted", [d.max, d.mean, d.over as f64, d.triangles as f64, d.worst as f64]);
}

// Exercises the full grid and deviation workflow from nurbs-grid-mesh/examples/coral.rs.
pub(super) fn dense() {
    let (degree, nu, nv) = (7, 29, 25);
    let ku = knots(nu, degree);
    let kv = knots(nv, degree);
    let greville = |k: &[f64], i| k[i + 1..=i + degree].iter().sum::<f64>() / degree as f64;
    let mut poles = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let (u, v) = (greville(&ku, i), greville(&kv, j));
            poles.push([10. * u, 10. * v, 12. * u * (1. - u) * (v - 0.5)]);
        }
    }
    let surface = NurbsSurface::new(degree, degree, ku, kv, nu, nv, poles, None).unwrap();
    observe("dense", &surface, &[domain(&surface, 64), circle(&surface, [0.47, 0.41], 0.19, 64, true)], false, 0.005);
}

fn observe(name: &str, surface: &NurbsSurface, boundaries: &[Vec<LoopPoint>], reverse: bool, tolerance: f64) {
    let mesh = mesh_trimmed(surface, boundaries, reverse, &MeshOptions::new(tolerance)).unwrap();
    let mut edges = BTreeMap::new();
    let mut area = 0.;
    let mut projected_area = 0.;
    let mut against = 0.;
    let sub = |a: [f64;3], b: [f64;3]| solidcore::Vec3::new(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
    for &triangle in &mesh.triangles {
        let [a,b,c] = triangle.map(|i| i as usize);
        let n = sub(mesh.positions[b],mesh.positions[a]).cross(sub(mesh.positions[c],mesh.positions[a]));
        area += n.length() / 2.;
        projected_area += n.z / 2.;
        let uv = |k| (mesh.uvs[a][k]+mesh.uvs[b][k]+mesh.uvs[c][k]) / 3.;
        let at = surface.evaluate(uv(0), uv(1)).unwrap();
        let orientation = sub(at.du,[0.;3]).cross(sub(at.dv,[0.;3]));
        if n.dot(orientation) < 0. { against += 1.; }
        for (x,y) in [(a,b),(b,c),(c,a)] {
            *edges.entry((x.min(y),x.max(y))).or_insert(0) += 1;
        }
    }
    let d = deviation(surface, &mesh, tolerance).unwrap();
    super::row(&format!("nurbs-trim-{name}"), [
        mesh.grid[0] as f64, mesh.grid[1] as f64, mesh.positions.len() as f64, mesh.triangles.len() as f64,
        mesh.dropped_degenerate as f64, area, projected_area, against, edges.values().filter(|&&n| n > 2).count() as f64,
        d.max, d.mean, d.over as f64, mesh.refined_lines as f64
    ]);
}

fn on(s: &NurbsSurface, [u,v]: [f64;2]) -> LoopPoint {
    LoopPoint { u, v, p: s.evaluate(u,v).unwrap().point }
}

fn circle(s: &NurbsSurface, [u,v]: [f64;2], r: f64, count: u32, reverse: bool) -> Vec<LoopPoint> {
    (0..count).map(|i| {
        let a = if reverse { -TAU } else { TAU } * f64::from(i) / f64::from(count);
        on(s, [u+r*a.cos(),v+r*a.sin()])
    }).collect()
}

fn domain(s: &NurbsSurface, count: u32) -> Vec<LoopPoint> {
    let side = |i| f64::from(i) / f64::from(count);
    (0..count).map(|i| on(s, [side(i),0.]))
        .chain((0..count).map(|i| on(s, [1.,side(i)])))
        .chain((0..count).map(|i| on(s, [1.-side(i),1.])))
        .chain((0..count).map(|i| on(s, [0.,1.-side(i)]))).collect()
}

fn quarter_torus() -> NurbsSurface {
    let ring = [([1.,0.],1.),([1.,1.],FRAC_1_SQRT_2),([0.,1.],1.)];
    let tube = [([7.,0.],1.),([7.,2.],FRAC_1_SQRT_2),([5.,2.],1.)];
    let mut poles = Vec::new();
    let mut weights = Vec::new();
    for ([cx,cy],wu) in ring {
        for ([r,z],wv) in tube {
            poles.push([cx*r,cy*r,z]);
            weights.push(wu*wv);
        }
    }
    NurbsSurface::new(2,2,knots(3,2),knots(3,2),3,3,poles,Some(&weights)).unwrap()
}

fn dome() -> NurbsSurface {
    let (ku, kv) = (knots(6,3),knots(7,3));
    let greville = |k: &[f64], i: usize| k[i+1..=i+3].iter().sum::<f64>() / 3.;
    let mut poles = Vec::new();
    for i in 0..6 {
        for j in 0..7 {
            let g = greville(&ku,i);
            let a = 1.5*PI*greville(&kv,j);
            poles.push([10.*g*a.cos(),10.*g*a.sin(),6.*(1.-g*g)]);
        }
    }
    NurbsSurface::new(3,3,ku,kv,6,7,poles,None).unwrap()
}
