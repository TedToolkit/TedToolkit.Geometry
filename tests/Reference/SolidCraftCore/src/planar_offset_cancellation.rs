// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::boolean::api_brep::{Boolean2d, Boolean2dOutcome, boolean_2d};
use solidcore::curve::curve::Curve;
use solidcore::kernel::UpstreamFixes;
use solidcore::mass::integrator::properties::brep_area;
use solidcore::primitive::{api_curves::create_rectangle, api_primitives::create_planar_circle, api_trim_ops::create_planar_faces};
use solidcore::{Brep, Kernel, Point3};
use std::error::Error;

#[derive(Clone, Copy)]
enum Shape {
    Rectangle(f64, f64, f64, f64),
    Disk(f64, f64, f64),
}

impl Shape {
    fn build(self, k: &mut Kernel) -> solidcore::Result<Brep> {
        match self {
            Shape::Rectangle(x, y, width, height) => {
                let center = Point3::new(x + width / 2., y + height / 2., 0.);
                let curves: Vec<_> = create_rectangle(center, width, height)?.into_iter().map(Curve::from).collect();
                create_planar_faces(k, &curves)
            }
            Shape::Disk(x, y, radius) => create_planar_circle(k, Point3::new(x, y, 0.), radius),
        }
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    use Shape::{Disk, Rectangle as Rect};
    let mut k = Kernel { fixes: UpstreamFixes::all(), ..Kernel::default() };
    for (key, left, right) in [
        ("partial", Rect(0., 0., 6., 4.), Rect(3., 1., 5., 4.)),
        ("identical", Rect(0., 0., 6., 4.), Rect(0., 0., 6., 4.)),
        ("hole", Rect(0., 0., 6., 4.), Rect(2., 1., 2., 2.)),
        ("split", Rect(0., 0., 6., 4.), Rect(2., -1., 2., 6.)),
        ("disjoint", Rect(0., 0., 6., 4.), Rect(7., 0., 2., 4.)),
        ("touching", Rect(0., 0., 6., 4.), Rect(6., 0., 2., 4.)),
        ("concentric-disks", Disk(0., 0., 3.), Disk(0., 0., 1.)),
        ("crossing-disks", Disk(0., 0., 3.), Disk(2., 0., 3.)),
    ] {
        let a = left.build(&mut k)?;
        let b = right.build(&mut k)?;
        let (a, b) = subtract_overlap(&mut k, a, b)?;
        emit(&mut k, key, vec![a, b])?;
    }
    let a = Rect(0., 0., 6., 4.).build(&mut k)?;
    let b = Rect(1., -1., 2., 6.).build(&mut k)?;
    let c = Rect(3., -1., 2., 6.).build(&mut k)?;
    let (a, b) = subtract_overlap(&mut k, a, b)?;
    let (a, c) = subtract_overlap(&mut k, a, c)?;
    emit(&mut k, "ordered-pairs", vec![a, b, c])?;
    Ok(())
}

// Exercise the same three kernel operations used by the private offset cancellation pass.
fn subtract_overlap(k: &mut Kernel, a: Brep, b: Brep) -> Result<(Brep, Brep), Box<dyn Error>> {
    let intersection = planar_boolean(k, a.clone_standing_for_self()?, b.clone_standing_for_self()?, Boolean2d::Intersection)?;
    if intersection.faces().is_empty() { return Ok((a, b)); }
    let left = planar_boolean(k, a.clone_standing_for_self()?, b.clone_standing_for_self()?, Boolean2d::Difference)?;
    let right = planar_boolean(k, b, a, Boolean2d::Difference)?;
    Ok((left, right))
}

fn planar_boolean(k: &mut Kernel, a: Brep, b: Brep, operation: Boolean2d) -> Result<Brep, Box<dyn Error>> {
    match boolean_2d(k, a, b, operation)? {
        Boolean2dOutcome::Result(result) => Ok(result),
        Boolean2dOutcome::Unassigned { .. } => Err("the planar Boolean left its result unassigned".into()),
    }
}

fn emit(k: &mut Kernel, key: &str, remainders: Vec<Brep>) -> Result<(), Box<dyn Error>> {
    print!("{key}");
    for mut sheet in remainders {
        let count = sheet.faces().len();
        let loops: usize = sheet.faces().iter().map(|(_, f)| f.loops.len()).sum();
        let area = if count == 0 { 0. } else { brep_area(k, &mut sheet, 1e-9)? };
        print!("\t{count}\t{loops}\t{area:.17e}");
    }
    println!();
    Ok(())
}
