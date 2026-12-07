use solidcore_ops::{make_box, make_sphere};
use solidcore_tess::{MeshTolerance, isoparms};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let box_body = make_box([0.; 3], [10., 6., 4.])?.to_record()?.0;
    let sphere = make_sphere([0.; 3], 4.)?.to_record()?.0;
    let tolerance = MeshTolerance::chord(0.04);
    let box_size = 152_f64.sqrt();
    let sphere_size = 192_f64.sqrt();
    let box_lines = isoparms(&box_body, 1, 1, tolerance.clone(), box_size)?;
    let mut lengths: Vec<f64> = box_lines.iter().map(|line| distance(line[0], *line.last().unwrap())).collect();
    lengths.sort_by(f64::total_cmp);
    print!("isoparms-box");
    for length in lengths { print!("\t{length:.17e}"); }
    println!();

    let sphere_lines = isoparms(&sphere, 5, 3, tolerance.clone(), sphere_size)?;
    let pole = |p: [f64; 3]| p[0].hypot(p[1]) < 1e-6;
    let meridians = sphere_lines.iter().filter(|line| pole(line[0]) && pole(*line.last().unwrap())).count();
    let closed = sphere_lines.iter().filter(|line| distance(line[0], *line.last().unwrap()) <= 1e-7).count();
    println!("isoparms-sphere\t{}\t{meridians}\t{closed}", sphere_lines.len());
    println!("isoparms-limits\t{}\t{}", isoparms(&sphere, 0, 0, tolerance.clone(), sphere_size)?.len(),
        u8::from(isoparms(&sphere, 1025, 0, tolerance, sphere_size).is_err()));
    Ok(())
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2])
}
