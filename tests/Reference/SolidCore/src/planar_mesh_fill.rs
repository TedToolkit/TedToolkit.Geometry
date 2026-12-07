use std::collections::{BTreeMap, BTreeSet};
use solidcore_tess::{PlanarFill, triangulate_planar, triangulate_union};

type Loop = Vec<[f64; 2]>;

pub(super) fn run() {
    let outline = rect(0., 0., 10., 10.);
    let hole = rect(3., 3., 7., 7.);
    let mut reverse = outline.clone();
    reverse.reverse();
    reverse.push(reverse[0]);
    observe("hole", triangulate_planar(&[outline.clone(), hole.clone()]));
    observe("order", triangulate_planar(&[hole.clone(), reverse]));
    observe("crossing-holes", triangulate_planar(&[outline.clone(), rect(8., 2., 12., 6.), rect(9., 4., 11., 8.)]));
    observe("concave", triangulate_planar(&[vec![[0.,0.],[4.,0.],[4.,1.],[1.,1.],[1.,4.],[0.,4.]]]));
    observe("collinear", triangulate_planar(&[vec![[0.,0.],[1.,0.],[2.,0.]]]));
    observe("overlap", triangulate_union(&[vec![rect(0., 0., 4., 3.)], vec![rect(2., 1., 6., 4.)]]));
    observe("abut", triangulate_union(&[vec![rect(0., 0., 4., 3.)], vec![rect(4., 1., 6., 2.)]]));
    observe("island", triangulate_union(&[vec![hole.clone(), outline.clone()], vec![rect(4., 4., 6., 6.)]]));
    observe("bridge", triangulate_union(&[vec![outline, hole], vec![rect(4., 2., 6., 8.)]]));
    observe("point-touch", triangulate_union(&[vec![rect(0., 0., 2., 2.)], vec![rect(2., 2., 4., 4.)]]));
    observe("coincident", triangulate_union(&[vec![rect(0., 0., 2., 2.)], vec![rect(0., 0., 2., 2.)]]));
    observe("slanted", triangulate_union(&[vec![vec![[0.,0.],[6.,0.],[0.,4.]]], vec![rect(1., 1., 5., 3.)]]));
    observe("invalid-short", triangulate_planar(&[vec![[0.,0.],[1.,0.],[0.,0.]]]));
    observe("invalid-finite", triangulate_planar(&[vec![[0.,0.],[1.,0.],[0.,f64::INFINITY]]]));
    observe("invalid-empty", triangulate_union(&[]));
    observe("invalid-region", triangulate_union(&[vec![]]));
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop {
    vec![[x0,y0],[x1,y0],[x1,y1],[x0,y1]]
}

fn observe(name: &str, result: solidcore_tess::Result<PlanarFill>) {
    let name = format!("planar-mesh-{name}");
    let Ok((points, triangles)) = result else {
        super::row(&name, [0.]);
        return;
    };
    let mut sides = BTreeMap::new();
    let mut used = BTreeSet::new();
    let mut area = 0.;
    let mut reversed = 0.;
    for [a, b, c] in &triangles {
        let [[x,y], [u,v], [s,t]] = [*a,*b,*c].map(|i| points[i as usize]);
        let twice = (u-x)*(t-y) - (v-y)*(s-x);
        area += twice * 0.5;
        if twice <= 0. { reversed += 1.; }
        used.extend([*a,*b,*c]);
        for (i,j) in [(*a,*b),(*b,*c),(*c,*a)] {
            *sides.entry((i.min(j),i.max(j))).or_insert(0u32) += 1;
        }
    }
    let length = sides.iter().filter(|(_, uses)| **uses == 1).map(|(&(a,b),_)| {
        let [[x,y],[u,v]] = [a,b].map(|i| points[i as usize]);
        (x-u).hypot(y-v)
    }).sum::<f64>();
    super::row(&name, [
        1., points.len() as f64, used.len() as f64, triangles.len() as f64,
        used.len() as f64 - sides.len() as f64 + triangles.len() as f64, area, length, reversed,
        sides.values().filter(|&&count| count > 2).count() as f64,
    ]);
}
