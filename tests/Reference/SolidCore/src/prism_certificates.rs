use std::f64::consts::TAU;

use solidcore_ops::{
    Body,
    make_box, make_cone, make_cylinder,
    prism::{extrude_planar_regions, prism_equivalent, prism_section, region_area},
};
use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2, Vec3, brep::Surface};

pub(super) fn run() {
    let cylinder = make_cylinder([50., 50., -3.], 5., 6.).unwrap();
    let read_at = |offset| Plane { origin: Vec3::new(offset, offset, 7.), ..Plane::XY };
    section("cylinder", &cylinder, &read_at(0.));
    section("origin-far", &cylinder, &read_at(1e4));
    section("origin-unresolvable", &cylinder, &read_at(1e20));
    section("too-wide", &make_box([0., 0., 0.], [1000., 1000., 1000.]).unwrap(), &Plane::XY);
    section("box", &make_box([1., -2., 3.], [8., 4., 12.]).unwrap(), &Plane::XY);
    section("displaced-wall", &changed_wall(&cylinder, 1000., 1.), &Plane::XY);
    section("short-wall", &changed_wall(&cylinder, 0., 0.5), &Plane::XY);
    let tapered = make_cone([0., 0., 0.], 5., 4., 6.).unwrap();
    section("tapered", &tapered, &Plane::XY);

    let drilled = |radius| solidcore_ops::boolean::boolean(
        make_box([0., 0., 0.], [20., 20., 10.]).unwrap(),
        make_cylinder([10., 10., -1.], radius, 12.).unwrap(),
        solidcore_ops::BooleanOp::Subtract,
    ).unwrap().unwrap();
    let base = drilled(6.);
    let twin = drilled(6.);
    section("drilled", &base, &Plane::XY);
    equivalent("drilled-twin", &base, &twin);
    equivalent("wider-hole", &base, &drilled(6.0001));
    let move_only = base.copy().unwrap();
    move_only.transform(&placement(false)).unwrap();
    equivalent("moved", &base, &move_only);

    let matrix = placement(true);
    let moved = base.copy().unwrap();
    moved.transform(&matrix).unwrap();
    twin.transform(&matrix).unwrap();
    section("tilted-axis", &moved, &Plane::XY);
    let vector = |i: usize| Vec3::new(matrix[i][0], matrix[i][1], matrix[i][2]);
    let moved_frame = Plane { origin: vector(3), x: vector(0), y: vector(1) };
    section("tilted-prism", &moved, &moved_frame);
    equivalent("tilted-twin", &moved, &twin);
    equivalent("different-axis", &base, &moved);
    equivalent("inconclusive", &cylinder, &tapered);

    let annulus = Region2 { outer: Loop2::circle(Vec2::ZERO, 8.), holes: vec![Loop2 { segs: vec![Seg2::Arc {
        center: Vec2::new(0.5, -0.4), radius: 3., start: 0.37, sweep: -TAU,
    }] }] };
    section("ring", &extrude_planar_regions(&Plane::XY, &[annulus], -2., 4.).unwrap(), &Plane::XY);
    let concave = Region2 {
        outer: Loop2::polygon(&[[0.,0.], [5.,0.], [5.,2.], [2.,2.], [2.,5.], [0.,5.]].map(|[x,y]| Vec2::new(x,y))),
        holes: vec![],
    };
    section("concave", &extrude_planar_regions(&Plane::XY, &[concave], 0., 2.).unwrap(), &Plane::XY);
    let sweep = Region2 { outer: Loop2::circle_from(Vec2::new(50., 50.), 5., 0.47), holes: vec![] };
    let alternate_seam = extrude_planar_regions(&Plane::XY, &[sweep], -3., 3.).unwrap();
    equivalent("cylinder-seam", &cylinder, &alternate_seam);
}

fn section(name: &str, body: &Body, plane: &Plane) {
    let measured = prism_section(body, plane).unwrap_or_else(|e| panic!("{name}: {e}"));
    let mut data = vec![0.];
    if let Some(s) = measured {
        let circular = s.region.outer.segs.iter().all(|seg| matches!(seg, Seg2::Arc { .. }));
        data = vec![1., s.lo, s.hi, region_area(&s.region).unwrap().value, s.region.holes.len() as f64,
            f64::from(circular), s.tolerance, s.volume.lo, s.volume.hi];
        if let Some(Seg2::Arc { center, radius, .. }) = s.region.outer.segs.first() {
            data.extend([center.x, center.y, *radius]);
        }
    }
    super::row(&format!("prism-section-{name}"), data);
}

fn equivalent(name: &str, first: &Body, second: &Body) {
    let observed = prism_equivalent(first, second).unwrap_or_else(|e| panic!("{name}: {e}"));
    super::row(&format!("prism-equivalent-{name}"), [observed.map(f64::from).unwrap_or(-1.)]);
}

fn changed_wall(body: &Body, offset: f64, scale: f64) -> Body {
    let (mut record, _) = body.to_record().unwrap();
    let wall = record.faces.iter_mut().find(|face| matches!(face.surface, Surface::Cylinder { .. })).unwrap();
    let Surface::Cylinder { frame, .. } = &mut wall.surface else { unreachable!() };
    frame.origin[2] += offset;
    let Some(Surface::RationalSpline { homogeneous, .. }) = &mut wall.nurbs else { unreachable!() };
    for point in homogeneous.iter_mut().flatten() {
        point[2] = -3. * point[3] + scale * (point[2] + 3. * point[3]) + offset * point[3];
    }
    Body::from_record(&record, true).unwrap().0
}

fn placement(tilt: bool) -> [[f64; 4]; 4] {
    let (sin, cos) = if tilt { 0.7_f64.sin_cos() } else { (0., 1.) };
    let n = [1., 2., 3.].map(|x| x / 14.0_f64.sqrt());
    let anti = [[0., n[2], -n[1]], [-n[2], 0., n[0]], [n[1], -n[0], 0.]];
    std::array::from_fn(|i| {
        if i == 3 {
            [30., 20., 10., 1.]
        } else {
            std::array::from_fn(|j| if j == 3 { 0. } else {
                cos * f64::from(i == j) + (1. - cos) * n[i] * n[j] + sin * anti[i][j]
            })
        }
    })
}
