use solidcore::{
    Result,
    geom::{extent1d::Extent1d, extent3d::Extent3d, pseudo_box::{LineHit, Projection, PseudoBox}},
    math::Vec3,
};

fn main() -> Result<()> {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let orthogonal = [Vec3::new(s, 0., -s), Vec3::new(0.5, s, 0.5), Vec3::new(0.5, -s, 0.5)];
    for mask in 0..8 {
        planar(&format!("flat-{mask}"), orthogonal, mask, 1e-12)?;
    }
    planar("skewed-first", [Vec3::X, Vec3::new(0.6, 0.8, 0.), Vec3::new(0., 0.8, 0.6)], 1, 1e-12)?;
    planar("strict-threshold", [Vec3::X, Vec3::Y, Vec3::Z], 1, 0.)?;

    let box3 = PseudoBox::from_extent3d(&Extent3d::from_bounds(0., 0., 0., 2., 3., 4.));
    println!("distance\t{:.17e}\t{:.17e}\t{:.17e}", box3.distance_to_point(Vec3::new(1., 1., 1.)),
        box3.distance_to_point(Vec3::new(5., 1., 1.)), box3.distance_to_point(Vec3::new(5., 7., 1.)));
    for (name, origin, direction) in [
        ("segment", Vec3::new(-1., 1., 1.), Vec3::X),
        ("graze", Vec3::new(-1., 1., 1.), Vec3::new(1., -1., 0.)),
        ("miss", Vec3::new(-1., 9., 1.), Vec3::X),
        ("zero-direction", Vec3::ZERO, Vec3::ZERO),
    ] {
        match box3.intersect_line(origin, direction) {
            Ok(LineHit::Segment(a, b)) => println!("{name}\t1\t2\t{a:.17e}\t{b:.17e}"),
            Ok(LineHit::Graze(t)) => println!("{name}\t1\t1\t{t:.17e}\t{t:.17e}"),
            Ok(LineHit::Miss) => println!("{name}\t1\t0"),
            Err(_) => println!("{name}\t0\t0"),
        }
    }
    let projected = box3.project_to_plane(&Projection::Parallel { point: Vec3::ZERO, normal: Vec3::Z })?;
    let bounds = Extent3d::from_pseudo_box(&projected);
    let (p, q) = (bounds.min(), bounds.max());
    println!("projection\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z, q.x, q.y, q.z);
    Ok(())
}

fn planar(name: &str, basis: [Vec3; 3], mask: usize, tolerance: f64) -> Result<()> {
    let mut box3 = PseudoBox::new();
    box3.set_basis(basis[0], basis[1], basis[2])?;
    for i in 0..3 {
        let range = if mask & (1 << i) == 0 { (-1., 2.) } else { (0.5, 0.5 + 1e-15) };
        box3.set_interval(i, Extent1d::from_min_max(range.0, range.1))?;
    }
    let hit = box3.is_planar(tolerance);
    let (p, n) = (hit.point, hit.normal);
    println!("{name}\t{}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
        u8::from(hit.is_planar), p.x, p.y, p.z, n.x, n.y, n.z, hit.deviation);
    Ok(())
}
