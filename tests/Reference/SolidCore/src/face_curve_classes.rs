#[allow(dead_code)]
mod face_curve_classification;

fn main() {
    face_curve_classification::run_typed_classes();
}

fn row(name: &str, values: impl IntoIterator<Item = f64>) {
    if !name.starts_with("face-curve-classification-") && !name.starts_with("face-spatial-curve-intervals-") {
        return;
    }
    print!("{name}");
    for value in values {
        print!("\t{value}");
    }
    println!();
}
