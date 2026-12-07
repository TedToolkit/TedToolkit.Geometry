// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::prism::gusset as kernel;
use solidcore_convert::{frame as convert, region2, seg2};
use solidcore_ops::frame_gusset::{self as gussets, Dimensions, Placement, Prepared, Support, SupportData, SupportFrames};
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};

const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const TOL: f64 = 1e-6;
const IDENTITY: [[f64; 4]; 4] = [
    [1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.],
];
const DIMS: Dimensions = Dimensions { leg1: 14., leg2: 11., thickness: 4., relief: 1., clip: 2., offset: 0. };

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
fn xyz(v: Vec3) -> [f64; 3] { [v.x, v.y, v.z] }
fn flag(v: bool) -> f64 { if v { 1. } else { 0. } }
fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Seg2> {
    let p = [Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)];
    (0..4).map(|i| Seg2::Line { a: p[i], b: p[(i + 1) % 4] }).collect()
}
fn scrambled(mut segs: Vec<Seg2>) -> Vec<Seg2> {
    if let Seg2::Line { a, b } = segs[1] { segs[1] = Seg2::Line { a: b, b: a }; }
    segs.swap(1, 3);
    segs
}
fn frames(plane: Plane, dx: f64) -> SupportFrames {
    let mut to_source = IDENTITY;
    let mut to_author = IDENTITY;
    to_source[3][0] = -dx;
    to_author[3][0] = dx;
    SupportFrames { plane: Plane { origin: plane.origin + X * dx, ..plane }, source: plane, to_source, to_author, tolerance: TOL }
}
fn values(plate: Prepared) -> impl Iterator<Item = f64> {
    let p = region2(&plate.profile);
    xyz(plate.plane.origin).into_iter().chain(xyz(plate.plane.x)).chain(xyz(plate.plane.y))
        .chain([plate.start, plate.end, kernel::regions_area(&[p.clone()]).unwrap(), p.outer.segs.len() as f64])
        .chain(p.outer.segs.into_iter().flat_map(|s| { let p = s.start(); [p.x, p.y] }))
}
fn area(data: &SupportData) -> f64 {
    kernel::regions_area(&data.regions.iter().map(region2).collect::<Vec<_>>()).unwrap()
}

fn main() {
    let a = frames(Plane::XY, 0.);
    let b = frames(Plane::XZ, 0.);
    let rect_a = rect(-20., 0., 30., 20.);
    let rect_b = rect(-15., -30., 25., 0.);
    let first = gussets::support(&a, &[vec![scrambled(rect_a.clone())]]).unwrap();
    let second = gussets::support(&b, &[vec![rect_b.clone()]]).unwrap();
    let from = first.data();
    let input_face_a = scrambled(rect(-20., 0., 5., 20.));
    let input_face_b = scrambled(rect(5., 0., 30., 20.));
    let hole = rect(12., 4., 14., 5.);
    let split = gussets::support(&a, &[vec![input_face_a], vec![hole, input_face_b]]).unwrap().data();
    row("support-material", [
        flag(from.frames == a), flag(Support::from_data(&from).unwrap().data() == from),
        from.regions.len() as f64, area(&from), split.regions.len() as f64,
        split.regions.iter().map(|r| r.holes.len()).sum::<usize>() as f64, area(&split),
    ]);
    let mut open = rect_a.clone();
    open.pop();
    row("support-refusals", [
        flag(gussets::support(&a, &[]).is_err()),
        flag(gussets::support(&a, &[vec![]]).is_err()),
        flag(gussets::support(&a, &[vec![open]]).is_err()),
        flag(gussets::support(&a, &vec![vec![]; 4097]).is_err()),
        flag(gussets::support(&a, &[vec![vec![]; 4097]]).is_err()),
        flag(Support::from_data(&SupportData { frames: a, regions: vec![] }).is_err()),
        flag(Support::from_data(&SupportData { frames: SupportFrames { tolerance: f64::NAN, ..a }, ..from.clone() }).is_err()),
    ]);
    let opposite = Plane { origin: X * 5. + Y * 3., x: X, y: -Y };
    let tipped = Plane { y: Vec3::new(0., (2e-5_f64).cos(), (2e-5_f64).sin()), ..Plane::XY };
    row("same-plane", [
        flag(gussets::support_plane(None, &opposite, 100., TOL).unwrap() == opposite),
        flag(gussets::support_plane(Some(&Plane::XY), &opposite, 100., TOL).unwrap() == Plane::XY),
        flag(gussets::support_plane(Some(&Plane::XY), &Plane { origin: Z * 0.01, ..Plane::XY }, 100., TOL).is_err()),
        flag(gussets::support_plane(Some(&Plane::XY), &tipped, 100., 0.001).is_err()),
        flag(gussets::support_plane(Some(&Plane::XY), &tipped, 1., 0.001).is_ok()),
    ]);
    row("support-pick", xyz(gussets::support_pick(&Plane::XY, Vec3::new(1., 2., 8.))));
    row("centered-gusset", values(gussets::prepare([&first, &second], DIMS, Placement::Center).unwrap()));
    row("positive-gusset", values(gussets::prepare([&first, &second], Dimensions { offset: 3., ..DIMS }, Placement::Positive).unwrap()));
    let moved = gussets::support(&frames(Plane::XZ, 5.), &[vec![rect_b.clone()]]).unwrap();
    row("translated-gusset", values(gussets::prepare([&first, &moved], DIMS, Placement::Negative).unwrap()));
    let first_kernel = convert::support_face(&from.frames, &from.regions);
    let moved_data = moved.data();
    let second_kernel = convert::support_face(&moved_data.frames, &moved_data.regions);
    let plan = kernel::plan([&first_kernel, &second_kernel], convert::dimensions(&DIMS), convert::placement(Placement::Negative)).unwrap();
    row("contact-strips", plan.contacts.into_iter().flat_map(|c| {
        let work = [c.maximum_uncovered, kernel::regions_area(std::slice::from_ref(&c.region)).unwrap()];
        work.into_iter().chain(c.region.outer.segs.into_iter().flat_map(|s| { let p = s.start(); [p.x, p.y] }))
    }));
    let obstructed = gussets::support(&a, &[vec![rect_a.clone(), rect(4.5, 6., 5.5, 9.)]]).unwrap();
    let disjoint = gussets::support(&frames(Plane::XZ, 100.), &[vec![rect_b]]).unwrap();
    row("gusset-refusals", [
        flag(gussets::prepare([&obstructed, &second], DIMS, Placement::Center).is_err()),
        flag(gussets::prepare([&first, &first], DIMS, Placement::Center).is_err()),
        flag(gussets::prepare([&first, &disjoint], DIMS, Placement::Center).is_err()),
        flag(gussets::prepare([&first, &second], Dimensions { thickness: 0.001, ..DIMS }, Placement::Center).is_err()),
        flag(gussets::prepare([&first, &second], Dimensions { relief: 13., ..DIMS }, Placement::Center).is_err()),
        flag(gussets::prepare([&first, &second], Dimensions { leg1: 21., ..DIMS }, Placement::Center).is_err()),
        flag(gussets::prepare([&first, &second], Dimensions { leg1: 23., ..DIMS }, Placement::Center).is_err()),
    ]);
    let p = Vec2::new;
    let arc = Seg2::Arc { center: p(1., 2.), radius: 3., start: 0.25, sweep: -3.2 };
    let conic = Seg2::Conic { a: p(0., 0.), apex: p(2., 5.), b: p(5., 1.), w: 0.55 };
    let cubic = Seg2::Cubic { p0: p(0., 0.), p1: p(1., 7.), p2: p(3., -6.), p3: p(6., 2.) };
    let line = Seg2::Line { a: p(2., 3.), b: p(6., -2.) };
    row("directional-extents", [(arc, p(1., 1.)), (conic, p(0., 1.)), (cubic, p(-0.2, 1.)), (line, p(2., 1.))]
        .into_iter().flat_map(|(s, e)| {
            let (a, b) = kernel::seg_extent(&seg2(&s), solidcore::math::Vec2::new(e.x, e.y)).unwrap();
            [a, b]
        }));
    let bad = Seg2::Conic { a: p(0., 0.), apex: p(2., 5.), b: p(5., 1.), w: -0.55 };
    let large = Seg2::Cubic { p0: p(0., 0.), p1: p(1., 1e14), p2: p(3., 4e13), p3: p(6., -2e13) };
    row("extent-refusals", [
        flag(kernel::seg_extent(&seg2(&bad), solidcore::math::Vec2::new(0., 1.)).is_err()),
        flag(kernel::seg_extent(&seg2(&large), solidcore::math::Vec2::new(0., 1.)).is_err()),
    ]);
    let material = Region2 { outer: Loop2 { segs: rect_a }, holes: vec![Loop2 { segs: rect(4.5, 6., 5.5, 9.) }] };
    row("hole-area", [kernel::regions_area(&[region2(&material)]).unwrap()]);
}
