// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::surface::{mid_joint::regions_area, mid_sheet as kernel};
use solidcore_ops::{BooleanOp, face_pair::OutwardPlane, mid_sheet::{self as mid, Frame, Wall}, prism::planar_regions_boolean};
use solidcore_record::{Loop2, Region2, Seg2, Vec2};
use std::f64::consts::FRAC_1_SQRT_2;

const WIDTH: f64 = 0.087;
const TOL: f64 = 1e-6;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
fn flag(v: bool) -> f64 { if v { 1. } else { 0. } }
fn tri(v: solidcore_ops::Result<bool>) -> f64 { v.map_or(-1., flag) }
fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region2 {
    Region2 { outer: Loop2::polygon(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)]), holes: vec![] }
}
fn erosion_row(key: &str, regions: &[Region2], width: f64) {
    let eroded = mid::eroded(regions, width, TOL).unwrap();
    let mut values = vec![eroded.len() as f64];
    if !eroded.is_empty() {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for region in &eroded {
            for segment in region.outer.segs.iter() {
                if let Seg2::Line { a, .. } = segment {
                    lo = [lo[0].min(a.x), lo[1].min(a.y)];
                    hi = [hi[0].max(a.x), hi[1].max(a.y)];
                }
            }
        }
        let native: Vec<_> = eroded.iter().map(solidcore_convert::region2).collect();
        let area = native.iter().map(|region| {
            regions_area(std::slice::from_ref(region)).unwrap()
        }).sum::<f64>();
        values.extend(lo);
        values.extend(hi);
        values.push(area);
    }
    row(key, values);
}

fn main() {
    let plate = |s: f64| Wall::Flat { face: OutwardPlane { point: [7., -3., 2.], outward: [0., 0., s] }, thickness: 2. };
    let rim = [[40., 0., 0.], [40., 30., 0.], [40., 30., 2.], [40., 0., 2.]];
    row("flat-wall", [
        tri(mid::wall_holds(&plate(5.), &rim, 0.)),
        tri(mid::wall_holds(&plate(5.), &[[40., 25., 2.], [40., 25., 16.]], 1e-6)),
        tri(mid::wall_holds(&plate(5.), &[[0., 0., 2. + 1e-7]], 1e-6)),
        tri(mid::wall_holds(&plate(5.), &[[0., 0., -2e-6]], 1e-6)),
        tri(mid::wall_holds(&plate(5.), &[], 0.)),
        tri(mid::wall_holds(&plate(1e200), &rim, 0.)),
        tri(mid::wall_holds(&plate(1e-215), &rim, 0.)),
    ]);
    let theta = 3_f64.to_radians();
    let wedge = |s: f64| Wall::Drafted {
        first: OutwardPlane { point: [0., 0., 2.], outward: [-theta.sin() * s, 0., theta.cos() * s] },
        second: OutwardPlane { point: [0.; 3], outward: [0., 0., -s] },
    };
    row("drafted-wall", [1., 1e200, 1e-215].into_iter().flat_map(|s| [
        tri(mid::wall_holds(&wedge(s), &[[5., 0., 1.]], 0.)),
        tri(mid::wall_holds(&wedge(s), &[[5., 0., 5.]], 0.)),
        tri(mid::wall_holds(&wedge(s), &[[5., 0., -1e-6]], 1e-5)),
    ]));
    let shell = |inner, outer, axis| Wall::Round { axis_point: [1., 2., 0.], axis, inner, outer };
    let round = shell(8., 10., [0., 0., -3.]);
    let s = 9. * FRAC_1_SQRT_2;
    row("round-wall", [
        tri(mid::wall_holds(&round, &[[9., 2., 50.], [11., 2., 50.], [1. + s, 2. + s, 50.]], 0.)),
        tri(mid::wall_holds(&round, &[[1., 2., 50.]], 1e-6)),
        tri(mid::wall_holds(&round, &[[12., 2., 0.]], 1e-6)),
        tri(mid::wall_holds(&round, &[[8.999999, 2., -10.]], 1.0001e-6)),
    ]);
    row("wall-refusals", [
        tri(mid::wall_holds(&plate(5.), &rim, f64::NAN)),
        tri(mid::wall_holds(&plate(5.), &rim, -1.)),
        tri(mid::wall_holds(&plate(5.), &[[f64::INFINITY, 0., 0.]], 0.)),
        tri(mid::wall_holds(&plate(0.), &rim, 0.)),
        tri(mid::wall_holds(&shell(5., 5., [0., 0., 1.]), &rim, 0.)),
        tri(mid::wall_holds(&shell(0., 5., [0., 0., 1.]), &rim, 0.)),
        tri(mid::wall_holds(&shell(1., 5., [0.; 3]), &rim, 0.)),
        tri(mid::wall_holds(&plate(5.), &vec![[0.; 3]; kernel::MAX_POINTS + 1], 0.)),
    ]);

    let rect3 = [[2., 1., 0.], [40., 1., 0.], [40., 1., 20.], [2., 1., 20.]];
    let mut l = [[0., 0., 5.], [40., 0., 5.], [40., 2., 5.], [2., 2., 5.], [2., 30., 5.], [0., 30., 5.]];
    let far = 2_f64.powi(27);
    let far_square = [[far, far, 0.], [far + 1., far, 0.], [far + 1., far + 1., 0.], [far, far + 1., 0.]];
    let l_area = mid::polygon_area(&l).unwrap();
    l.reverse();
    row("polygon-area", [
        mid::polygon_area(&rect3).unwrap(), l_area, mid::polygon_area(&l).unwrap(),
        mid::polygon_area(&[[0., 0., 0.], [2., 0., 0.], [0., 2., 2.]]).unwrap(),
        mid::polygon_area(&rect3[..2]).unwrap(), mid::polygon_area(&[]).unwrap(), mid::polygon_area(&far_square).unwrap(),
        flag(mid::polygon_area(&[[f64::NAN, 0., 0.]]).is_err()),
        flag(mid::polygon_area(&vec![[0.; 3]; kernel::MAX_POINTS + 1]).is_err()),
    ]);
    let plane = OutwardPlane { point: [0., 0., 1.], outward: [0., 0., -2.] };
    let f = Frame { origin: [0., 0., 1.], x: [0., 1., 0.], y: [-1., 0., 0.] };
    let projected = mid::onto_plane(&plane, [5., 7., 9.]).unwrap();
    let uv = mid::in_frame(&f, [5., 7., 9.]).unwrap();
    row("projection-and-frame", projected.into_iter().chain(uv).chain(mid::from_frame(&f, uv).unwrap()).chain([
        flag(mid::onto_plane(&OutwardPlane { outward: [0.; 3], ..plane }, [0.; 3]).is_err()),
        flag(mid::in_frame(&f, [f64::NAN, 0., 0.]).is_err()),
        flag(mid::from_frame(&f, [0., f64::INFINITY]).is_err()),
    ]));

    let narrow = rect(50., 9.99, 150., 10.);
    let square = rect(0., 0., 1., 1.);
    let side = 1.04 * WIDTH;
    erosion_row("strip", std::slice::from_ref(&narrow), WIDTH);
    erosion_row("wide-enough", &[rect(0., 0., side, side)], WIDTH);
    erosion_row("square", std::slice::from_ref(&square), WIDTH);
    erosion_row("separate-regions", &[square.clone(), narrow.clone()], WIDTH);
    let joined = planar_regions_boolean(&[square.clone()], &[rect(1., 0.5, 100., 0.51)], BooleanOp::Union, TOL).unwrap();
    erosion_row("joined-strip", &joined, WIDTH);

    let ring_loop = |r: f64, reverse: bool| {
        let c = FRAC_1_SQRT_2;
        let mut points = [[1., 0.], [c, c], [0., 1.], [-c, c], [-1., 0.], [-c, -c], [0., -1.], [c, -c]];
        if reverse { points.reverse(); }
        Loop2::polygon(&points.map(|[x, y]| Vec2::new(r * x, r * y)))
    };
    let ring = Region2 { outer: ring_loop(0.51, false), holes: vec![ring_loop(0.49, true)] };
    erosion_row("thin-ring", &[ring], 1.);
    erosion_row("empty", &[], f64::NAN);
    row("erosion-refusals", [0., -1., f64::NAN, f64::INFINITY].into_iter().flat_map(|w| [
        flag(mid::eroded(std::slice::from_ref(&narrow), w, TOL).is_err()),
    ]));
    let native = solidcore_convert::region2(&square);
    let copies = kernel::eroding_copies(&[native], 0.2).unwrap();
    row("eroding-copies", [copies.len() as f64].into_iter().chain(copies.into_iter().flat_map(|c| {
        let point = c[0].outer.segs[0].start();
        [point.x, point.y]
    })));
}
