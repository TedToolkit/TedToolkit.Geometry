use solidcore::geom::polynomial::{solve_cubic, solve_quadratic, solve_quartic, Roots};

fn main() {
    for (name, data) in [
        ("quadratic", [2., 3., 1.]), ("quadratic-repeat", [1., 2., 1.]),
        ("quadratic-none", [1., -1., 1.]), ("quadratic-linear", [2., 4., 0.]),
        ("quadratic-zero", [0., 2., 1.]), ("quadratic-roundoff", [1. + 1e-8, 2., 1.]),
    ] {
        row(name, &data, 1e-12, solve_quadratic(&data, 1e-12));
    }
    for (name, data) in [
        ("cubic-three", [6., 11., 6., 1.]), ("cubic-triple", [1., 3., 3., 1.]),
        ("cubic-double", [2., 5., 4., 1.]), ("cubic-one", [1., 0., 0., 1.]),
        ("cubic-fallback", [2., 3., 1., 0.]),
    ] {
        row(name, &data, 1e-12, solve_cubic(&data, 1e-12));
    }
    for (name, data, tol) in [
        ("quartic-four", [-24., -38., -13., 2., 1.], 1e-12),
        ("quartic-one", [1., 4., 6., 4., 1.], 1e-12),
        ("quartic-two", [2., 7., 9., 5., 1.], 1e-12),
        ("quartic-square", [1., 0., -2., 0., 1.], 1e-12),
        ("quartic-fallback", [6., 11., 6., 1., 0.], 1e-12),
        ("quartic-none", [1., 0., 0., 0., 1.], 1e-12),
        ("quartic-zero", [0., -1., 0., 0., 1.], 1e-12),
        ("quartic-empty-resolvent", [-30., 0., -100., 0., 5.], 2.),
    ] {
        row(name, &data, tol, solve_quartic(&data, tol));
    }
}

fn row(name: &str, coefficients: &[f64], tol: f64, roots: Roots) {
    print!("{name}\t{tol:.17e}\t{}", coefficients.len());
    for val in coefficients.iter().chain(roots.as_slice()) {
        print!("\t{val:.17e}");
    }
    println!();
}
