// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

//! Captures the pinned private interval algorithms directly from the clean vendored source.

#[allow(dead_code)]
#[path = "../../../../externals/solidcraft/solidcore/crates/solidcore/src/blend/fillet_section/interval.rs"]
mod interval;
#[path = "../../../../externals/solidcraft/solidcore/crates/solidcore/src/teeth/bound.rs"]
mod bound;

// The source files resolve these paths inside their native crate. Rust 1.99's next_up
// has the same double-by-double behavior as the vendored compatibility implementation.
mod blend {
    pub mod fillet_section {
        pub(crate) use crate::interval;
    }
}
mod geom {
    pub use solidcore::geom::vector3d;
    pub mod certified {
        pub fn next_up(x: f64) -> f64 { x.next_up() }
    }
}
mod teeth {
    pub use solidcore::teeth::outline;
}

use bound::Bend;
use interval::Ivl;
use solidcore::math::det;

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn ends(x: Ivl) -> [f64; 2] { [x.lo, x.hi] }

fn pair(x: (Ivl, Ivl)) -> [f64; 4] { [x.0.lo, x.0.hi, x.1.lo, x.1.hi] }

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }

fn main() {
    row("pi", ends(bound::pi()));
    row("point-series", [0., -0., 1.0e-300, -0.000037, 0.5, -1., std::f64::consts::PI, 10_000., -1_048_576.]
        .into_iter().flat_map(|x| pair(bound::sin_cos_at(x)).into_iter().chain(ends(bound::atan_at(x)))));
    row("wide-angles", [f64::NAN, f64::INFINITY, 1.0e300].into_iter().flat_map(|x| pair(bound::sin_cos_at(x))));
    row("atan-intervals", [Ivl::new(-1.0e6, -3.), Ivl::new(-0.5, 0.25), Ivl::new(2., 1.0e300),
        Ivl::new(f64::NEG_INFINITY, 0.), Ivl::new(0., f64::INFINITY)].into_iter().flat_map(|x| ends(bound::atan_over(x))));
    row("angle-intervals", [Ivl::new(-3., -2.7), Ivl::new(0., 0.25), Ivl::new(99_999.75, 100_000.25),
        Ivl::new(-1., 9.), Ivl::whole()].into_iter().flat_map(|x| pair(bound::sin_cos(x))));
    row("squares", [Ivl::new(-1., 2.), Ivl::new(0., 0.), Ivl::new(2., 3.), Ivl::new(-4., -2.), Ivl::new(0., 1.0e-200)]
        .into_iter().flat_map(|x| ends(bound::sqr(x))));
    let (middle, radius) = bound::half_width(-2.5, 0.75);
    let held = [Ivl::new(1., 2.), Ivl::new(-1., 1.)];
    row("box-and-distance", [middle, radius, bound::magnitude(held), bound::off([0., 0.], held),
        bound::apart([3., 0.], [0., 4.])]);
    row("rotate", bound::rotated_ivl(Ivl::new(0.125, 0.375), held).into_iter().flat_map(ends));
    let (value, slope, curvature) = (bound::exact(1.), bound::exact(-2.), bound::exact(2.));
    row("taylor", [bound::taylor(value, slope, curvature, 0.5),
        bound::taylor_from_end(value, slope, curvature, 0.5, true),
        bound::taylor_from_end(value, slope, curvature, 0.5, false)].into_iter().flat_map(ends));

    let mut circles = Vec::new();
    for radius in [0.01, 1., 250.] {
        for (from, step) in [(0.3, 1.0e-6), (-2., 1.0e-3), (1., 0.1), (4., 0.5)] {
            let to = from + step;
            let (s0, c0) = det::sin_cos(from);
            let (s1, c1) = det::sin_cos(to);
            let a = [radius * c0, radius * s0];
            let b = [radius * c1, radius * s1];
            let (sine, cosine) = bound::sin_cos(Ivl::new(from, to));
            let r = bound::exact(radius);
            let bend = Bend { first: [bound::neg(r * sine), r * cosine], second: [bound::neg(r * cosine), bound::neg(r * sine)],
                second_size: radius };
            let held_on = |at| { let (s, c) = bound::sin_cos_at(at); [r * c, r * s] };
            let error = bound::off(a, held_on(from)).max(bound::off(b, held_on(to)));
            let width = (to - from).next_up();
            circles.extend([radius, from, to, width, error, a[0], a[1], b[0], b[1]]);
            circles.extend(bend.first.into_iter().chain(bend.second).flat_map(ends));
            circles.extend([bound::chord_bound(width, a, b, error, &bend), bound::chord_bound(width, b, a, error, &bend)]);
        }
    }
    row("circular-chords", circles);

    let bend = Bend { first: [Ivl::new(2., 4.), Ivl::new(1., 2.)], second: [bound::exact(2.), bound::exact(1.)],
        second_size: 5_f64.sqrt().next_up() };
    let a = [1., 0.5];
    let b = [4., 2.];
    let stalled = Bend { first: [Ivl::new(-1., 2.), Ivl::new(-1., 2.)], ..bend };
    row("chord-choices", [bound::chord_bound(1., a, b, 0., &bend), bound::chord_bound(1., b, a, 0., &bend),
        bound::chord_bound(1., a, b, 0., &stalled), bound::chord_bound(1., a, a, 0., &bend),
        bound::chord_bound(1., a, b, 2., &bend)]);
    row("unknown-bounds", [flag(!bound::exact(f64::INFINITY).is_finite()), flag(!bound::sqr(Ivl::new(f64::NAN, 1.)).is_finite()),
        flag(!bound::atan_at(f64::NAN).is_finite()), flag(!bound::atan_over(Ivl::new(0., f64::NAN)).is_finite()),
        flag(bound::off([f64::NAN, 0.], held).is_infinite()), flag(bound::chord_bound(1., a, b, -1., &bend).is_infinite()),
        flag(bound::chord_bound(1., [f64::NAN, 0.], b, 0., &bend).is_infinite()),
        flag(bound::chord_bound(1., a, b, 0., &Bend::unknown()).is_infinite())]);
}
