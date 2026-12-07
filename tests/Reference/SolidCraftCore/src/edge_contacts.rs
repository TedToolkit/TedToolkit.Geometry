// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the geometry of solidcore-ops/src/edge_contacts_tests.rs.

use solidcore::kernel::UpstreamFixes;
use solidcore::primitive::api_primitives::{create_box, create_sphere};
use solidcore::query::edge_contacts::{FacePlane, SideEdge, flush_edges as kernel_flush, side_edges};
use solidcore::topology::{EdgeId, FaceId};
use solidcore::{Kernel, Point3};
use solidcore_ops::body::{Body, make_box, make_sphere};
use solidcore_ops::boolean::{BooleanOp, boolean};
use solidcore_ops::edge_contacts::flush_edges;

const TOL: f64 = 1e-6;

fn emit(key: &str, rows: impl IntoIterator<Item = Vec<f64>>) {
    print!("{key}");
    for row in rows {
        for value in row {
            print!("\t{value:.17e}");
        }
    }
    println!();
}

fn contact(mut run: [[f64; 3]; 2], mut gap: [f64; 2], air: [f64; 3]) -> Vec<f64> {
    // A separately constructed box can choose the opposite edge orientation.
    if run[0] > run[1] {
        run.swap(0, 1);
        gap.swap(0, 1);
    }
    run.into_iter().flatten().chain(gap).chain(air).collect()
}

fn on(key: &str, edges: &Body, faces: &Body, reach: f64) {
    let sides = edges.side_edges(&edges.to_record().unwrap().1, TOL).unwrap();
    let found = faces.edges_on_faces(&faces.to_record().unwrap().1, &sides, reach, TOL).unwrap();
    emit(key, found.into_iter().map(|j| contact(j.run, j.gap, j.air)));
}

fn flush(key: &str, a: &Body, b: &Body, reach: f64) {
    let first = a.side_edges(&a.to_record().unwrap().1, TOL).unwrap();
    let second = b.side_edges(&b.to_record().unwrap().1, TOL).unwrap();
    emit(key, flush_edges(&first, &second, reach, TOL).into_iter().map(|j| contact(j.run, j.gap, j.air)));
}

fn blocker(key: &str, b: &Body, run: [[f64; 3]; 2], air: [f64; 3], tol: f64) {
    let found = b.open_stretches(run, [1., 3.], air, tol).unwrap();
    emit(key, found.into_iter().map(|o| o.t.into_iter().chain(o.run.into_iter().flatten()).chain(o.gap).collect()));
}

fn box_at(x: f64, y: f64, z: f64, dx: f64, dy: f64, dz: f64) -> Body {
    make_box([x, y, z], [dx, dy, dz]).unwrap()
}

fn side(id: u32, ends: [[f64; 3]; 2], facing: [f64; 3], flush: [f64; 3]) -> SideEdge {
    let p = |[x, y, z]: [f64; 3]| Point3::new(x, y, z);
    let plane = |normal| FacePlane { point: p(ends[0]), normal: p(normal) };
    SideEdge {
        edge: EdgeId::from_index(id), ends: ends.map(p),
        faces: [(FaceId::from_index(2 * id), plane(facing)), (FaceId::from_index(2 * id + 1), plane(flush))],
        inward: [Point3::new(0., 0., 0.); 2],
    }
}

fn synthetic(key: &str, a: SideEdge, b: SideEdge, reach: f64) {
    emit(key, kernel_flush(&[a], &[b], reach, TOL).into_iter().map(|j| {
        contact(j.run.map(|p| [p.x, p.y, p.z]), j.gap, [j.air.x, j.air.y, j.air.z])
    }));
}

fn main() {
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    let mut unit_box = create_box(&mut k, Point3::new(0., 0., 0.), 1., 2., 3.).unwrap();
    let mut sphere = create_sphere(&mut k, Point3::new(0., 0., 0.), 1.).unwrap();
    emit("candidate-box", side_edges(&k, &mut unit_box, TOL).unwrap().into_iter().flat_map(|side| {
        let mut ends = side.ends.map(|p| [p.x, p.y, p.z]);
        if ends[0] > ends[1] {
            ends.swap(0, 1);
        }
        side.faces.into_iter().zip(side.inward).map(move |((_, plane), inward)| {
            let n = plane.normal;
            ends.into_iter().flatten().chain([n.x, n.y, n.z, inward.x, inward.y, inward.z]).collect()
        })
    }));
    emit("candidate-sphere", [vec![side_edges(&k, &mut sphere, TOL).unwrap().len() as f64]]);

    let base = box_at(-30., -30., -5., 60., 60., 5.);
    let plate = |z| box_at(-4., -20., z, 8., 40., 40.);
    on("tee", &plate(0.), &base, 5.);
    on("tee-reversed", &base, &plate(0.), 5.);
    on("tee-gap", &plate(1.), &base, 5.);
    on("tee-overlap", &plate(-0.3), &base, 5.);
    on("tee-beyond-reach", &plate(1.), &base, 0.5);
    let bar = box_at(4., -20., 0., 2., 40., 1.);
    on("narrow-bar", &box_at(0., -1., 1., 320., 2., 40.), &bar, 5.);
    let slot = box_at(0.3, -10., -6., 0.6, 20., 7.);
    let cut = boolean(box_at(-30., -30., -5., 60., 60., 5.), slot, BooleanOp::Subtract).unwrap().unwrap();
    on("narrow-slot", &box_at(-20., -4., 0., 40., 8., 40.), &cut, 5.);
    let leaning = box_at(-20., 0., 0., 40., 8., 40.);
    let (c, s) = (0.866_025_403_784_438_6, 0.5);
    leaning.transform(&[[1., 0., 0., 0.], [0., c, s, 0.], [0., -s, c, 0.], [0., 0., 0., 1.]]).unwrap();
    on("leaning", &leaning, &base, 1.);

    let lower = box_at(0., 0., 0., 60., 40., 3.);
    let upper = box_at(40., 0., 3., 60., 40., 3.);
    on("lap-down", &upper, &lower, 5.);
    on("lap-up", &lower, &upper, 5.);
    flush("lap", &lower, &upper, 5.);
    flush("lap-reversed", &upper, &lower, 5.);
    let left = box_at(0., 0., 0., 50., 40., 5.);
    let right = box_at(52., 0., 0., 48., 40., 5.);
    flush("butt", &left, &right, 5.);
    flush("butt-beyond-reach", &left, &right, 1.5);
    flush("butt-raised", &left, &box_at(52., 0., 1., 48., 40., 5.), 5.);
    flush("tee-flush", &base, &plate(0.), 5.);

    let ends = [[0., 0., 0.], [10., 0., 0.]];
    let a = side(1, ends, [0., 1., 0.], [0., 0., 1.]);
    let b = side(2, [[0., 1., 0.], [10., 2., 0.]], [0., -1., 0.], [0., 0., 1.]);
    synthetic("reach-one-sided", a, b, 1.995);
    synthetic("reach-one-sided-reversed", b, a, 1.995);
    synthetic("reach-angled", a, b, 2.5);
    synthetic("reach-angled-reversed", b, a, 2.5);
    let level = side(2, ends, [0., -1., 0.], [0., 0., 1.]);
    let turned = side(2, ends, [0., -1., 0.], [0., 0.173_648_177_666_930_3, 0.984_807_753_012_208]);
    synthetic("flush-coplanar", a, level, 5.);
    synthetic("flush-tilted", a, turned, 5.);

    let corner = [[-60., 10., 0.], [60., 10., 0.]];
    let air = [0., 1., 1.];
    let wide_base = box_at(-60., -60., -10., 120., 120., 10.);
    let wall = box_at(-60., 0., 0., 120., 10., 80.);
    on("wall", &wall, &wide_base, 5.);
    let upright = box_at(-5., 10., 0., 10., 40., 80.);
    blocker("block-corner", &upright, corner, air, TOL);
    blocker("block-corner-huge-air", &upright, corner, [0., 1e200, 1e200], TOL);
    blocker("clear-back", &upright, [[-60., 0., 0.], [60., 0., 0.]], air, TOL);
    blocker("block-cover", &box_at(40., 10., 5., 20., 10., 3.), [[50., 0., 5.], [50., 40., 5.]], [0., 0., 1.], TOL);
    blocker("clear-sphere", &make_sphere([0., 0., 0.], 1.).unwrap(), [[-10., 1.005, -0.1], [10., 1.005, -0.1]], [0., 0., 1.], 0.01);
    blocker("block-sliver", &box_at(0., 10., 0., 1e-4, 10., 10.), corner, air, 0.001);
    blocker("clear-sliver", &box_at(0., 10.01, 0., 1e-4, 10., 10.), corner, air, 0.001);
    blocker("block-large-corner", &box_at(-0.5, 1e4, 0., 1., 3., 3.), [[-1e6, 1e4, 0.], [1e6, 1e4, 0.]], air, 1.);
    blocker("block-sphere", &make_sphere([0., 0., 0.], 1.).unwrap(), [[-2., 0., 0.], [2., 0., 0.]], [0., 0., 1.], TOL);
}
