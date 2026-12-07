use solidcore::{math::Vec2, query::point_identity::ordered_nearby_points};

fn main() {
    let old: Vec<_> = (0..20_000).map(|i| Vec2::new(f64::from(i), 0.)).collect();
    let moved: Vec<_> = old.iter().map(|p| Vec2::new(p.x, 1e-8)).collect();
    observe("sparse", &old, &moved, 1e-6, 100_000);
    observe("no-budget", &old, &moved, 1e-6, 0);
    let old: Vec<_> = (0..20_000).map(|i| Vec2::new(100_000. + f64::from(i) * 0.01, 100_000.)).collect();
    let moved: Vec<_> = old.iter().map(|p| Vec2::new(p.x + 1e-5, p.y)).collect();
    observe("translated", &old, &moved, 1e-6, 20_000);
    observe("translated-budget", &old, &moved, 1e-6, 19_999);
    let old = [Vec2::ZERO, Vec2::new(2e-8, 0.)];
    observe("permuted", &old, &[old[1], old[0]], 1e-6, 100);
    observe("duplicates", &old, &[Vec2::new(1e-8, 0.); 2], 1e-6, 100);
    observe("invalid-tolerance", &old, &old, f64::NAN, 100);
    observe("different-length", &old, &old[..1], 1e-6, 100);
    observe("too-many", &[Vec2::ZERO; 20_001], &[Vec2::ZERO; 20_001], 1e-6, 100);
    observe("nonfinite-point", &[Vec2::new(f64::INFINITY, 0.)], &[Vec2::ZERO], 1e-6, 100);
    observe("overflow", &[Vec2::new(f64::MAX, 0.)], &[Vec2::new(-f64::MAX, 0.)], 1e-6, 100);
    observe("overflow-competitor", &[Vec2::ZERO, Vec2::new(-1.3e308, -1.3e308)],
        &[Vec2::new(6.5e307, 0.), Vec2::new(-1.3e308, -1.3e308)], 1., 100);
    observe("outside-tolerance", &[Vec2::ZERO], &[Vec2::new(1., 0.)], 0.1, 100);
    observe("empty", &[], &[], 1e-6, 0);
    observe("threshold", &[Vec2::ZERO, Vec2::new(4., 0.)], &[Vec2::new(3., 0.), Vec2::new(4., 0.)], 1., 100);
    observe("signed-zero", &[Vec2::ZERO], &[Vec2::new(-0., 0.)], 1e-6, 1);
}

fn observe(name: &str, old: &[Vec2], new: &[Vec2], within: f64, work: usize) {
    let old_record: Vec<_> = old.iter().map(|p| solidcore_record::Vec2::new(p.x, p.y)).collect();
    let new_record: Vec<_> = new.iter().map(|p| solidcore_record::Vec2::new(p.x, p.y)).collect();
    let encode = |answer: Option<bool>| answer.map_or(-1, i32::from);
    let kernel = encode(ordered_nearby_points(old, new, within, work).ok());
    let outcome = encode(solidcore_ops::point_identity::ordered_nearby_points(&old_record, &new_record, within, work).ok());
    assert_eq!(kernel, outcome, "{name}");
    println!("{name}\t{outcome}");
}
