use solidcore::{
    Result,
    geom::{extent3d::Extent3d, grid::{ElementSource, Grid, GridItem}},
    math::{BIG_DOUBLE, Vec3},
};

type SpatialGrid = Grid<i32>;

fn unit_grid(n: usize) -> Result<SpatialGrid> {
    SpatialGrid::new(&Extent3d::from_bounds(0., 0., 0., 1., 1., 1.), [n, n, n])
}

fn main() -> Result<()> {
    let bound = Extent3d::from_bounds(0., 0., 0., 2., 4., 6.);
    let shaped = SpatialGrid::new(&bound, [2, 4, 3])?;
    let size = shaped.voxel_size();
    println!("construction\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
        size.x, size.y, size.z, yes(shaped.voxel([1, 3, 2]).is_ok()), yes(shaped.voxel([2, 0, 0]).is_err()),
        yes(SpatialGrid::new(&bound, [0, 1, 1]).is_err()), yes(SpatialGrid::new(&bound, [usize::MAX, 2, 1]).is_err()));
    let mut grid = unit_grid(4)?;
    for (name, point) in [
        ("address-interior", Vec3::new(0.3, 0.6, 0.99)),
        ("address-maximum", Vec3::new(1., 1., 1.)),
        ("address-clamped", Vec3::new(-5., 2., 0.5)),
    ] {
        let ([x, y, z], outside) = grid.voxel_address(point);
        println!("{name}\t{x}\t{y}\t{z}\t{}", yes(outside));
    }
    let cell = grid.voxel_bbox([1, 2, 3]);
    let (lo, hi) = (cell.min(), cell.max());
    println!("voxel-box\t{}\t{}\t{}\t{}\t{}\t{}", lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
    let item = Extent3d::from_bounds(0.1, 0.1, 0.1, 0.4, 0.2, 0.1);
    print!("registration");
    for [x, y, z] in grid.find_voxels_in_box(&item) {
        print!("\t{x}\t{y}\t{z}");
    }
    let id = grid.add_element(ElementSource::UserData(7), &item)?;
    let GridItem::User(value) = grid.element(id)?.item() else { unreachable!() };
    println!("\t{}\t{}\t{}", grid.voxel([1, 0, 0])?.grid_elements().unwrap()[0].0, value,
        yes(grid.voxel([2, 0, 0])?.grid_elements().is_none()));

    let mut grid = unit_grid(4)?;
    add(&mut grid, 1, [0.1, 0.4, 0.4, 0.2, 0.6, 0.6])?;
    add(&mut grid, 2, [0.6, 0.45, 0.45, 0.7, 0.55, 0.55])?;
    assert!(!grid.setup_3ddda(Vec3::new(2., 0.5, 0.5), Vec3::new(-3., 0., 0.))?);
    let [x, y, z] = grid.dda().address;
    println!("ray-start\t{x}\t{y}\t{z}\t{:.17e}", grid.dda().ray_t);
    step("ray-first", &mut grid, BIG_DOUBLE)?;
    step("ray-last", &mut grid, BIG_DOUBLE)?;
    println!("ray-ended\t{}", yes(grid.step_3ddda(BIG_DOUBLE).is_err()));
    println!("ray-miss\t{}", yes(grid.setup_3ddda(Vec3::new(2., 2., 2.), Vec3::X)?));
    println!("ray-short\t{}", yes(grid.setup_3ddda(Vec3::ZERO, Vec3::new(1e-7, 0., 0.)).is_err()));

    let mut sorted = unit_grid(1)?;
    add(&mut sorted, 10, [0.4, 0.4, 0.4, 0.8, 0.6, 0.6])?;
    add(&mut sorted, 11, [0.2, 0.4, 0.4, 0.7, 0.6, 0.6])?;
    add(&mut sorted, 12, [0.4, 0.4, 0.4, 0.5, 0.6, 0.6])?;
    let start = Vec3::new(-1., 0.5, 0.5);
    assert!(!sorted.setup_3ddda(start, Vec3::X)?);
    step("ray-sorted", &mut sorted, BIG_DOUBLE)?;
    assert!(!sorted.setup_3ddda(start, Vec3::X)?);
    step("ray-distance-limit", &mut sorted, 1.3)?;

    let mut inside = unit_grid(4)?;
    add(&mut inside, 20, [0.2, 0.4, 0.4, 0.8, 0.6, 0.6])?;
    assert!(!inside.setup_3ddda(Vec3::new(0.45, 0.5, 0.5), Vec3::X)?);
    let [x, y, z] = inside.dda().address;
    println!("inside-start\t{x}\t{y}\t{z}\t{:.17e}", inside.dda().ray_t);
    step("inside-first", &mut inside, BIG_DOUBLE)?;
    step("inside-exit", &mut inside, BIG_DOUBLE)?;

    let mut outside = unit_grid(4)?;
    add(&mut outside, 30, [1.2, 0.4, 0.4, 1.5, 0.6, 0.6])?;
    assert!(!outside.setup_3ddda(start, Vec3::X)?);
    step("outside-element", &mut outside, BIG_DOUBLE)?;

    let bounds = Extent3d::from_bounds(-1e-4, -1e-4, -1e-4, 1e300, 1.0001, 1.0001);
    let mut huge = SpatialGrid::new(&bounds, [10, 10, 10])?;
    assert!(!huge.setup_3ddda(Vec3::new(1.000003, 0.5, 0.5), Vec3::X)?);
    println!("stalled-native\t{}", yes(huge.step_3ddda(BIG_DOUBLE).is_err()));
    Ok(())
}

fn yes(value: bool) -> u8 { u8::from(value) }

fn add(grid: &mut SpatialGrid, value: i32, c: [f64; 6]) -> Result<()> {
    grid.add_element(ElementSource::UserData(value), &Extent3d::from_bounds(c[0], c[1], c[2], c[3], c[4], c[5]))?;
    Ok(())
}

fn step(name: &str, grid: &mut SpatialGrid, limit: f64) -> Result<()> {
    let hits = grid.step_3ddda(limit)?;
    print!("{name}\t{}\t{}", yes(hits.exited_grid), hits.elements.len());
    for (i, id) in hits.elements.into_iter().enumerate() {
        let GridItem::User(value) = grid.element(id)?.item() else { unreachable!() };
        print!("\t{}\t{value}\t{:.17e}\t{:.17e}", id.0, hits.min_distances[i], hits.max_distances[i]);
    }
    println!();
    Ok(())
}
