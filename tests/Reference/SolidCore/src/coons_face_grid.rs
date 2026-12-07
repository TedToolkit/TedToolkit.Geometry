#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/coons.rs"]
mod coons;

use solidcore::Vec3;

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    let corners = [[0., 0.], [10., 0.], [8., 2.], [2., 2.]];
    let trapezoid = sampled(&corners, [2, 2, 2, 2]);
    observe("trapezoid", trapezoid.clone(), |uv, p| coons::coons(uv, p, [1., 1.], 1000, 1., None));
    observe("trapezoid-reversed", trapezoid.into_iter().rev().collect(), |uv, p| coons::coons(uv, p, [1., 1.], 1000, 1., None));
    let square = [[0., 0.], [4., 0.], [4., 4.], [0., 4.]];
    observe("transition", sampled(&square, [20, 4, 4, 4]), |uv, p| coons::coons(uv, p, [1., 1.], 1000, 1., None));
    observe("refine", sampled(&corners, [1, 1, 1, 1]), |uv, p| {
        coons::coons(uv, p, [1., 1.], 1000, f64::INFINITY, Some(&|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) <= 2.))
    });
    observe("limit", corners.to_vec(), |uv, p| coons::coons(uv, p, [1., 1.], 3, 0.5, None));
    let bevel = vec![[0., 0.], [1.5, 0.], [1.5, 0.625], [1., 1.], [0., 1.]];
    observe("extra-corner", bevel.clone(), |uv, p| coons::coons(uv, p, [1., 1.], 1000, 0.5, None));
    observe("explicit-corners", bevel.clone(), |uv, p| coons::coons_at(uv, p, [0, 1, 3, 4], 1000, 0.5, None));
    observe("best-corners", bevel, |uv, p| coons::coons_best(uv, p, [4., 6.], 1000, 0.5));
    let concave = vec![[0., 0.], [4., 0.], [0.2, 0.2], [0., 3.]];
    observe("fold", concave, |uv, p| coons::coons(uv, p, [1., 1.], 1000, 0.125, None));
    let pole = sampled(&corners, [1, 1, 4, 1]);
    observe_spatial("pole", &pole, |x, y| if y == 2. { Vec3::new(5., 2., 0.) } else { Vec3::new(x, y, 0.) },
        |uv, p| coons::coons(uv, p, [1., 1.], 1000, 1., None));
    Ok(())
}

fn sampled(corners: &[[f64; 2]; 4], counts: [usize; 4]) -> Vec<[f64; 2]> {
    let mut uv = Vec::new();
    for (side, count) in counts.into_iter().enumerate() {
        let (a, b) = (corners[side], corners[(side + 1) % 4]);
        for i in 0..count {
            let t = i as f64 / count as f64;
            uv.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]);
        }
    }
    uv
}

type Grid = (Vec<[f64; 2]>, Vec<[u32; 3]>);

fn observe(name: &str, uv: Vec<[f64; 2]>, action: impl FnOnce(&[[f64; 2]], &[Vec3]) -> Option<Grid>) {
    observe_spatial(name, &uv, |x, y| Vec3::new(x, y, 0.), action);
}

fn observe_spatial(name: &str, uv: &[[f64; 2]], lift: impl Fn(f64, f64) -> Vec3,
    action: impl FnOnce(&[[f64; 2]], &[Vec3]) -> Option<Grid>) {
    let spatial: Vec<_> = uv.iter().map(|&[x, y]| lift(x, y)).collect();
    let mut row = vec![uv.len() as f64];
    for (&[u, v], point) in uv.iter().zip(&spatial) {
        row.extend([u, v, point.x, point.y, point.z]);
    }
    if let Some((extra, triangles)) = action(uv, &spatial) {
        row.push(extra.len() as f64);
        row.extend(extra.into_iter().flatten());
        row.extend(triangles.into_iter().flatten().map(f64::from));
    } else {
        row.push(-1.);
    }
    print!("{name}");
    for value in row {
        print!("\t{value:.17e}");
    }
    println!();
}
