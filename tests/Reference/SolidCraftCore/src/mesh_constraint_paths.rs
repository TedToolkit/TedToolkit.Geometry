use spade::handles::FixedVertexHandle;
use spade::{
    ConstrainedDelaunayTriangulation, Intersection, LineIntersectionIterator, Point2,
    PositionInTriangulation, Triangulation,
};
use std::collections::{BTreeSet, HashMap};

type Cdt = ConstrainedDelaunayTriangulation<Point2<f64>>;
include!(concat!(env!("OUT_DIR"), "/constrain_existing.rs"));

const CORNERS: [[f64; 2]; 4] = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];
const TRIANGLES: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn invariants(result: &Constrained, clockwise: bool) -> [f64; 4] {
    let mut area = 0.;
    let mut winding = true;
    let mut sides = BTreeSet::new();
    for &[a, b, c] in &result.triangles {
        let [p, q, r] = [a, b, c].map(|id| result.points[id as usize]);
        let signed = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
        area += signed.abs() * 0.5;
        winding &= if clockwise { signed < 0. } else { signed > 0. };
        sides.extend([[a, b], [b, c], [c, a]].map(|[a, b]| [a.min(b), a.max(b)]));
    }
    let embedded = result.paths.iter().all(|path| path.windows(2)
        .all(|pair| sides.contains(&[pair[0].min(pair[1]), pair[0].max(pair[1])])));
    [area, f64::from(winding), f64::from(embedded), result.paths.len() as f64]
}

fn compare(name: &str, points: &[[f64; 2]], triangles: &[[u32; 3]], paths: &[Vec<[f64; 2]>], clockwise: bool) {
    let result = constrain_existing(points, triangles, paths).expect("native arrangement");
    assert_eq!(&result.points[..points.len()], points);
    row(name, invariants(&result, clockwise).into_iter().chain([result.points.len() as f64, result.triangles.len() as f64]));
    for (i, path) in result.paths.iter().enumerate() {
        row(&format!("{name}-{i}"), path.iter().flat_map(|&id| result.points[id as usize]));
    }
}

fn dense() {
    let cells = 20usize;
    let mut uv = Vec::new();
    let mut triangles = Vec::new();
    for y in 0..=cells {
        for x in 0..=cells {
            uv.push([x as f64 / cells as f64, y as f64 / cells as f64]);
            if x < cells && y < cells {
                let a = (y * (cells + 1) + x) as u32;
                triangles.extend([[a, a + 1, a + 22], [a, a + 22, a + 21]]);
            }
        }
    }
    let guides = 16usize;
    let mut paths = Vec::new();
    for y in 0..=guides {
        for x in 0..=guides {
            if x < guides {
                paths.push((0..=24).map(|i| [(x as f64 + i as f64 / 24.) / guides as f64, y as f64 / guides as f64]).collect());
            }
            if y < guides {
                paths.push((0..=24).map(|i| [x as f64 / guides as f64, (y as f64 + i as f64 / 24.) / guides as f64]).collect());
            }
        }
    }
    let result = constrain_existing(&uv, &triangles, &paths).expect("sixteen-cell guide grid");
    row("grid", invariants(&result, false));
    assert_eq!(&result.points[..uv.len()], &uv);
    row("grid-endpoints", result.paths.iter().flat_map(|path| {
        [path[0], *path.last().unwrap()].into_iter().flat_map(|id| result.points[id as usize])
    }));
}

fn main() {
    let paths = [vec![[0., 0.25], [1., 0.25]], vec![[0.5, 0.], [0.5, 1.]], vec![[0., 0.75], [1., 0.75]]];
    compare("positive", &CORNERS, &TRIANGLES, &paths, false);
    compare("negative", &CORNERS, &[[0, 2, 1], [0, 3, 2]], &paths, true);
    compare("near", &CORNERS, &TRIANGLES,
        &[vec![[0., 0.5], [1., 0.5]], vec![[0., 0.5 + 1e-12], [1., 0.5 + 1e-12]]], false);
    compare("overlap", &CORNERS, &TRIANGLES,
        &[vec![[0.125, 0.5], [0.875, 0.5]], vec![[0.75, 0.5], [0.25, 0.5]], vec![[0.5, 0.125], [0.5, 0.875]]], false);
    let mut tiny = CORNERS;
    tiny[1][0] = 1e-100;
    let mut nonfinite = CORNERS;
    nonfinite[0][0] = f64::NAN;
    row("refusals", [
        constrain_existing(&nonfinite, &TRIANGLES, &paths).is_none(),
        constrain_existing(&CORNERS, &[[0, 1, 99]], &paths).is_none(),
        constrain_existing(&CORNERS, &TRIANGLES, &[vec![[0.5, 0.5], [0.5, 0.5]]]).is_none(),
        constrain_existing(&tiny, &TRIANGLES, &paths).is_none(),
        constrain_existing(&CORNERS, &[[0, 1, 2], [0, 3, 2]], &paths).is_none(),
    ].map(f64::from));
    dense();
}
