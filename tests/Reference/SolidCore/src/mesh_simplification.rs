use solidcore_record::Vec3;
use solidcore_tess::simplify::{Level, levels, levels_from_indexed_facets};

pub(super) fn run() {
    let (p, t) = flat_grid(8);
    metrics("mesh-simplify-sheet", &levels(&p, &t, &[64, 24, 8]));
    let (p, t) = sphere(50., 24);
    metrics("mesh-simplify-sphere", &levels(&p, &t, &[552, 240, 120]));

    let p = [Vec3::new(-10., 0., 0.), Vec3::new(1., 0., 0.), Vec3::ZERO, Vec3::new(1., 1., 0.),
        Vec3::new(-0., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(f64::NAN, 0., 0.)];
    let t = [[2, 1, u32::MAX], [4, 1, 5], [2, 4, 3], [1, 3, 5], [2, 6, 5]];
    mesh("mesh-simplify-vertex-order", &levels(&p, &t, &[1]));
    mesh("mesh-simplify-triangle-order", &levels_from_indexed_facets(&p, &t, &[1]));
    metrics("mesh-simplify-empty", &levels(&p, &[[2, 1, u32::MAX], [2, 4, 3], [2, 6, 5]], &[0]));
}

fn metrics(name: &str, levels: &[Level]) {
    let mut row = vec![levels.len() as f64];
    for level in levels {
        let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = -lo;
        for p in &level.positions {
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        let mut area = 0.;
        let mut volume = 0.;
        let mut edges = std::collections::BTreeMap::new();
        for t in &level.triangles {
            let [a, b, c] = t.map(|i| {
                let p = level.positions[i as usize];
                solidcore::Vec3::new(p.x, p.y, p.z)
            });
            let n = (b - a).cross(c - a);
            area += (n.x * n.x + n.y * n.y + n.z * n.z).sqrt() * 0.5;
            volume += a.dot(b.cross(c)) / 6.;
            for (i, j) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let data = edges.entry((i.min(j), i.max(j))).or_insert((0, 0));
                data.0 += 1;
                data.1 += if i < j { 1 } else { -1 };
            }
        }
        let boundary = edges.values().filter(|&&(n, _)| n == 1).count();
        let invalid = edges.values().filter(|&&(n, sum)| n > 2 || n == 2 && sum != 0).count();
        row.extend([level.positions.len() as f64, level.triangles.len() as f64, level.error, area, volume,
            lo.x, lo.y, lo.z, hi.x, hi.y, hi.z, boundary as f64, invalid as f64]);
    }
    super::row(name, row);
}

fn mesh(name: &str, levels: &[Level]) {
    let mut row = vec![levels.len() as f64];
    for level in levels {
        row.extend([level.positions.len() as f64, level.triangles.len() as f64, level.error]);
        row.extend(level.positions.iter().flat_map(|p| [p.x, p.y, p.z, f64::from(p.x.is_sign_negative())]));
        row.extend(level.triangles.iter().flatten().map(|&i| f64::from(i)));
    }
    super::row(name, row);
}

fn flat_grid(n: u32) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let at = |i, j| Vec3::new(f64::from(i), f64::from(j) * 0.5, 0.);
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            append(&mut vertices, &mut triangles, [a, b, c]);
            append(&mut vertices, &mut triangles, [a, c, d]);
        }
    }
    (vertices, triangles)
}

fn sphere(radius: f64, n: u32) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let at = |i, j| {
        let t = std::f64::consts::PI * f64::from(i) / f64::from(n);
        let p = std::f64::consts::TAU * f64::from(j % (2 * n)) / f64::from(2 * n);
        let radial = if i == 0 || i == n { 0. } else { t.sin() };
        Vec3::new(radius * radial * p.cos(), radius * radial * p.sin(), radius * t.cos())
    };
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for i in 0..n {
        for j in 0..2 * n {
            let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
            if i > 0 {
                append(&mut vertices, &mut triangles, [a, c, d]);
            }
            if i + 1 < n {
                append(&mut vertices, &mut triangles, [a, b, c]);
            }
        }
    }
    (vertices, triangles)
}

fn append(vertices: &mut Vec<Vec3>, triangles: &mut Vec<[u32; 3]>, triangle: [Vec3; 3]) {
    let k = vertices.len() as u32;
    vertices.extend(triangle);
    triangles.push([k, k + 1, k + 2]);
}
