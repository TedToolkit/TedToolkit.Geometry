use std::collections::{BTreeMap, BTreeSet};
use nurbs_grid_mesh::triangulate_planar;
use solidcore::Vec3;

pub(super) fn run() {
    let mut square = vec![
        [-10.,-10.,0.],[10.,-10.,0.],[10.,10.,0.],[-10.,10.,0.],
        [-4.,-4.,0.],[4.,-4.,0.],[4.,4.,0.],[-4.,4.,0.],
    ];
    observe("hole", &square, &[0,1,2,3], &[vec![4,5,6,7]]);
    observe("reverse", &square, &[3,2,1,0], &[vec![7,6,5,4]]);
    let tilt = |p: &[f64;3]| [25. + 0.6*p[0], -50. + 0.8*p[0], 10. + p[1]];
    let placed: Vec<_> = square.iter().map(tilt).collect();
    observe("oblique", &placed, &[0,1,2,3], &[vec![7,6,5,4]]);
    square[4..].copy_from_slice(&[[-8.,-6.,0.],[-2.,-6.,0.],[-2.,1.,0.],[-8.,1.,0.]]);
    square.extend([[2.,-2.,0.],[6.,-2.,0.],[6.,6.,0.],[2.,6.,0.]]);
    observe("bridge-stalled", &square, &[0,1,2,3], &[vec![4,5,6,7],vec![8,9,10,11]]);
    square[4..].copy_from_slice(&[[-8.,-8.,0.],[-4.,-8.,0.],[-4.,-4.,0.],[-8.,-4.,0.],
        [3.,3.,0.],[6.,3.,0.],[6.,6.,0.],[3.,6.,0.]]);
    observe("two-holes", &square, &[0,1,2,3], &[vec![4,5,6,7],vec![8,9,10,11]]);
    let reflex = [
        [-10.,-10.,0.],[10.,-10.,0.],[10.,10.,0.],[4.,10.,0.],
        [4.,-2.,0.],[-4.,-2.,0.],[-4.,10.,0.],[-10.,10.,0.],
    ];
    observe("reflex", &reflex, &[0,1,2,3,4,5,6,7], &[]);
    observe("invalid-index", &square, &[0,1,2,90], &[]);
    observe("invalid-hole", &square, &[0,1,2,3], &[vec![4,5]]);
    observe("invalid-outline", &[[0.,0.,0.],[1.,1.,0.],[2.,2.,0.]], &[0,1,2], &[]);
    let outside: Vec<_> = square.iter().enumerate().map(|(i, &p)| if i >= 4 { [p[0]+40.,p[1],p[2]] } else { p }).collect();
    observe("outside-hole", &outside, &[0,1,2,3], &[vec![4,5,6,7]]);
}

fn observe(name: &str, points: &[[f64;3]], outer: &[usize], holes: &[Vec<usize>]) {
    let key = format!("indexed-planar-{name}");
    let Ok(triangles) = triangulate_planar(points, outer, holes) else {
        super::row(&key, [0.]);
        return;
    };
    let mut edges = BTreeMap::new();
    let mut used = BTreeSet::new();
    let mut area = Vec3::ZERO;
    let mut magnitude = 0.;
    let at = |index: usize| Vec3::new(points[index][0],points[index][1],points[index][2]);
    for &[a,b,c] in &triangles {
        let v = (at(b)-at(a)).cross(at(c)-at(a)) * 0.5;
        area += v;
        magnitude += v.length();
        used.extend([a,b,c]);
        for (i,j) in [(a,b),(b,c),(c,a)] {
            *edges.entry((i.min(j),i.max(j))).or_insert(0) += 1;
        }
    }
    super::row(&key, [1.,triangles.len() as f64,used.len() as f64,magnitude,area.x,area.y,area.z,
        edges.values().filter(|&&uses| uses == 1).count() as f64]);
}
