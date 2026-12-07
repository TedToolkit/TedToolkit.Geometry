pub use solidcore::{error, geom, kernel, math};

mod blend {
    pub mod fillet_section {
        pub use solidcore::blend::fillet_section::{interval, station};

        // The native knot-cut helper is crate-private. The projected proof only
        // asks for positive-length, position-continuous cuts. Supply that adapter
        // using the pinned public span selector; the actual proof below is unchanged.
        pub mod certificate {
            use solidcore::{blend::fillet_section::station::span, Result, SolidError};

            pub fn knot_cuts(knots: &[f64], degree: usize, count: usize, lo: f64, hi: f64, continuity: usize)
                -> Result<Vec<(f64, f64, usize)>> {
                assert_eq!(continuity, 0);
                let refused = |reason| SolidError::Unsupported { operation: "reference knot cuts", reason };
                if !(lo >= knots[degree] && hi <= knots[count] && lo < hi) {
                    return Err(refused("outside the knot domain"));
                }
                let mut cuts = vec![lo];
                for &knot in knots {
                    if knot > lo && knot < hi && cuts.last() != Some(&knot) {
                        if knots.iter().filter(|&&k| k == knot).count() > degree {
                            return Err(refused("discontinuous knot line"));
                        }
                        cuts.push(knot);
                    }
                }
                cuts.push(hi);
                Ok(cuts.windows(2).map(|ab| (ab[0], ab[1], span(knots, degree, count, ab[0]))).collect())
            }
        }
    }
}

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore/src/intersect/topology_solver/projected_residual.rs"]
mod native;

use solidcore::blend::fillet_section::{interval::Ivl, station::Nurbs};
use solidcore::geom::extent2d::Extent2d;
use solidcore::kernel::Kernel;
use solidcore::math::Vec3;
use solidcore::surface::sphere::{Sphere, SphereOptions};
use solidcore::Result;

fn main() -> Result<()> {
    let k = Kernel::default();
    let domain = Extent2d::from_bounds(0., 0., 1., 1.);
    let hidden = make_net(2, 2, vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 0., 1., 1., 1.],
        (0..9).flat_map(|i| [if i / 3 == 1 { 2. } else { 0. }, if i % 3 == 1 { 2. } else { 0. }, 0., 1.]).collect());
    observe("hidden-tight", &k, &hidden, &domain, Vec3::ZERO, Vec3::Z, 1.4142135623731238);
    observe("hidden-too-small", &k, &hidden, &domain, Vec3::ZERO, Vec3::Z, 1.4);
    observe("hidden-clipped", &k, &hidden, &Extent2d::from_bounds(0., 0., 0.25, 0.25), Vec3::ZERO, Vec3::Z, 1.07);
    observe("zero-view", &k, &hidden, &domain, Vec3::ZERO, Vec3::ZERO, 0.);

    let piece_knots = vec![0., 0., 0., 0.5, 1., 1., 1.];
    let linear_knots = vec![0., 0., 1., 1.];
    let strip = make_net(2, 1, piece_knots, linear_knots.clone(),
        [0., 2., 4., 8.].into_iter().flat_map(|x| [x, 0., 0., 1., x, 0., 0., 1.]).collect());
    observe("first-span", &k, &strip, &Extent2d::from_bounds(0., 0., 0.5, 1.), Vec3::ZERO, Vec3::Z, 3.01);
    observe("second-span", &k, &strip, &domain, Vec3::ZERO, Vec3::Z, 8.01);
    observe("insufficient-span-bound", &k, &strip, &domain, Vec3::ZERO, Vec3::Z, 7.99);

    let rational = |scale| make_net(1, 1, linear_knots.clone(), linear_knots.clone(),
        [0., 0., 0., 1., 0., 2., 0., 1., 2., 0., 0., 2., 2., 2., 0., 2.].map(|x| x * scale).to_vec());
    observe("rational-scaled-view", &k, &rational(1.), &domain, Vec3::ZERO, Vec3::Z * 2., 8. + 1e-12);
    observe("rational-scaled-homogeneous", &k, &rational(3.), &domain, Vec3::ZERO, Vec3::Z * 2., 8. + 1e-12);
    observe("rational-too-small", &k, &rational(1.), &domain, Vec3::ZERO, Vec3::Z * 2., 7.99);
    let mut invalid_weight = rational(1.);
    invalid_weight.pw[3] = -1.;
    observe("nonpositive-weight", &k, &invalid_weight, &domain, Vec3::ZERO, Vec3::Z, 10.);

    let exact = make_net(1, 1, linear_knots.clone(), linear_knots.clone(),
        vec![0., 0., 0., 1., 0., 0., 0., 1., 1., 0., 0., 1., 1., 0., 0., 1.]);
    observe("exact-attained", &k, &exact, &domain, Vec3::ZERO, Vec3::Z, 1.);
    let jumps = make_net(1, 1, vec![0., 0., 0.5, 0.5, 1., 1.], linear_knots,
        [0., 1., 100., 100.].into_iter().flat_map(|x| [x, 0., 0., 1., x, 0., 0., 1.]).collect());
    observe("upper-jump", &k, &jumps, &Extent2d::from_bounds(0., 0., 0.5, 1.), Vec3::ZERO, Vec3::Z, 2.);
    observe("interior-jump", &k, &jumps, &domain, Vec3::ZERO, Vec3::Z, 101.);
    observe("starts-on-jump", &k, &jumps, &Extent2d::from_bounds(0.5, 0., 1., 1.), Vec3::ZERO, Vec3::Z, 101.);

    for (degree, name) in [(8, "degree-eight"), (9, "degree-nine")] {
        let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
        let controls = (0..(degree + 1).pow(2)).flat_map(|i| {
            [(i / (degree + 1)) as f64 / degree as f64, (i % (degree + 1)) as f64 / degree as f64, 0., 1.]
        }).collect();
        let net = make_net(degree, degree, knots.clone(), knots, controls);
        observe(name, &k, &net, &domain, Vec3::ZERO, Vec3::Z, 2.);
    }
    for (latitude, upper, name) in [(-60., 0.8605551275464095, "sphere"), (15., 0.8435180406909434, "sphere-band")] {
        let mut sphere = Sphere::new(&k, Vec3::new(0., 0., -1.), Vec3::X, Vec3::Y,
            Extent2d::from_bounds(0., latitude, 360., 60.), 0.5, SphereOptions::default())?;
        sphere.make_nurb(&k)?;
        let net = Nurbs::of(sphere.base().base())?;
        observe(name, &k, &net, &domain, Vec3::new(0.2, 0.3, 2.), Vec3::Z, upper);
        emit_net(&format!("{name}-net"), &net);
    }
    intervals();
    Ok(())
}

fn make_net(p: usize, q: usize, u: Vec<f64>, v: Vec<f64>, pw: Vec<f64>) -> Nurbs {
    Nurbs { p, q, nu: u.len() - p - 1, nv: v.len() - q - 1, u, v, pw }
}

fn observe(name: &str, k: &Kernel, net: &Nurbs, domain: &Extent2d, query: Vec3, normal: Vec3, upper: f64) {
    let bounded = native::maximum_is_bounded(k, net, domain, query, normal, upper).unwrap_or(false);
    println!("{name}\t{}", u8::from(bounded));
}

fn emit_net(name: &str, net: &Nurbs) {
    print!("{name}\t{}\t{}\t{}\t{}", net.p, net.q, net.u.len(), net.v.len());
    for value in net.u.iter().chain(&net.v).chain(&net.pw) {
        print!("\t{value:.17e}");
    }
    println!();
}

fn intervals() {
    let x = Ivl::new(0.3, 0.7);
    for (name, result) in [
        ("interval-add", Ivl::from(0.1).add_ulp(Ivl::from(0.2))),
        ("interval-add-zero", x.add_ulp(Ivl::from(0.))),
        ("interval-product", Ivl::new(1., 2.).mul_ulp(Ivl::new(-3., 0.5))),
        ("interval-product-one", x.mul_ulp(Ivl::from(1.))),
        ("interval-product-zero", x.mul_ulp(Ivl::from(0.))),
        ("interval-divide", Ivl::from(1.).div_ulp(Ivl::from(3.))),
        ("interval-divide-one", x.div_ulp(Ivl::from(1.))),
        ("interval-divide-point", Ivl::from(0.3).div_ulp(Ivl::from(0.3))),
        ("interval-divide-singular", Ivl::from(1.).div_ulp(Ivl::new(-1., 1.))),
        ("interval-subtract-point", Ivl::from(0.3).sub_ulp(Ivl::from(0.3))),
        ("interval-subtract-range", x.sub_ulp(x)),
        ("interval-whole-zero", Ivl::whole().mul_ulp(Ivl::from(0.))),
        ("interval-overflow", Ivl::from(f64::MAX).add_ulp(Ivl::from(f64::MAX))),
    ] {
        if result.is_finite() {
            println!("{name}\t1\t{:.17e}\t{:.17e}", result.lo, result.hi);
        } else {
            println!("{name}\t0\t0\t0");
        }
    }
}
