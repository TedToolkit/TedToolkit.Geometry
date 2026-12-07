// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::Vec3;
use solidcore::eval::plan::{EvalCurve, EvalSurface};
use size::{Rules, Turn};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};

#[path = "../../../../.reference/solidcore-legacy/crates/solidcore-tess/src/mesher/uv.rs"]
#[allow(unused_imports)]
pub(crate) mod uv;

// These are the parts of mesher/{edges,size}.rs used by the directly included UV planner.
mod edges {
    use crate::vec::VecExt as _;
    use solidcore::Vec3;

    pub(super) const QUARTER_TURN: f64 = std::f64::consts::FRAC_PI_2 * (1.0 + 1e-9);

    pub(super) fn turn(a: Vec3, b: Vec3) -> f64 {
        let (la, lb) = (a.len(), b.len());
        if !(la > 0.0 && lb > 0.0) {
            return 0.0;
        }
        (a.dot(b) / (la * lb)).clamp(-1.0, 1.0).acos()
    }
}

pub(crate) mod size {
    #[derive(Clone, Copy)]
    pub(crate) struct Turn {
        pub angle: f64,
        pub floor: f64,
    }

    impl Turn {
        pub(super) fn exceeds(&self, angle: f64, sag: f64) -> bool {
            sag > self.floor && angle > self.angle
        }
    }

    pub(crate) struct Rules {
        pub tol: f64,
        pub max_len: f64,
        pub turn: Option<Turn>,
    }
}

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    let cylinder = revolved(3., 3., 4.);
    let cone = revolved(0., 3., 4.);
    let tiny = revolved(0.0001, 0.0001, 4.);
    let quarter = quarter_cylinder();
    let saddle = EvalSurface::nurbs(
        [1, 1], [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]], [2, 2],
        vec![[0.,0.,0.,1.], [1.,0.,0.,1.], [0.,1.,0.,1.], [1.,1.,1.,1.]],
    );
    let run_axis = |name, s, d, range, across, chord, angle, length, cap| {
        let rules = rules(chord, angle, length);
        let lines = uv::divide(s, d, range, across, &rules, rules.max_len, cap);
        print_values(name, lines);
    };
    let unlimited = f64::INFINITY;
    run_axis("cylinder-turn", &cylinder, 1, (0., TAU), (0., 1.), 0.01, None, unlimited, 8192);
    run_axis("cylinder-axis", &cylinder, 0, (0., 1.), (0., TAU), 0.01, None, unlimited, 8192);
    run_axis("cylinder-side", &cylinder, 0, (0., 1.), (0., TAU), 0.01, None, 0.5, 8192);
    run_axis("cylinder-facet", &cylinder, 1, (0., TAU), (0., 1.), 0.4, Some(0.23), unlimited, 8192);
    run_axis("cylinder-coarse", &cylinder, 1, (0., TAU), (0., 1.), 100., None, unlimited, 8192);
    run_axis("tiny-facet", &tiny, 1, (0., TAU), (0., 1.), 0.01, Some(0.05), unlimited, 8192);
    run_axis("quarter-inside", &quarter, 1, (0., FRAC_PI_2), (0., 40.), 3., None, unlimited, 8192);
    run_axis("quarter-rounding", &quarter, 1, (-6.7e-13, FRAC_PI_2), (0., 40.), 3., None, unlimited, 8192);
    run_axis("exact-ends", &cylinder, 1, (-1.010485317689877, 1.083909784703316), (0., 1.), 0.01, None, unlimited, 8192);
    run_axis("line-cap", &cylinder, 1, (0., TAU), (0., 1.), 1e-8, None, unlimited, 10);
    let anchored = uv::refine(&cylinder, 1, &[0., 0.37, 1.1, PI], (0., 1.), &rules(0.08, None, 0.7), 0.7, 8192);
    print_values("anchors", anchored);

    for (name, surface, a, b, chord, angle, side) in [
        ("diagonal-saddle", &saddle, [0., 0.], [1., 1.], 0.1, None, unlimited),
        ("side-saddle", &saddle, [0., 0.], [1., 0.], 0.01, None, unlimited),
        ("length-saddle", &saddle, [0., 0.], [1., 0.], 0.01, None, 0.9),
        ("pole-chord", &cone, [0., 0.], [0.6, 1.], 0.8, None, unlimited),
        ("pole-facet", &cone, [0., 0.], [0.6, 1.], 0.8, Some(0.4), unlimited),
    ] {
        let rules = rules(chord, angle, side);
        println!("{name}\t{}", u8::from(uv::fine_between(surface, &rules, rules.max_len, a, b)));
    }
    Ok(())
}

fn rules(chord: f64, angle: Option<f64>, max_len: f64) -> Rules {
    Rules { tol: chord, max_len, turn: angle.map(|angle| Turn { angle, floor: chord * 0.001 }) }
}

fn print_values(name: &str, values: Vec<f64>) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn revolved(r0: f64, r1: f64, height: f64) -> EvalSurface {
    EvalSurface::Revolved {
        profile: EvalCurve { degree: 1, knots: vec![0.,0.,1.,1.], ctrl: vec![[r0,0.,0.,1.], [r1,0.,height,1.]] },
        origin: Vec3::ZERO,
        axis: Vec3::Z,
        transform: [[1.,0.,0.,0.], [0.,1.,0.,0.], [0.,0.,1.,0.]],
        swap: false,
    }
}

fn quarter_cylinder() -> EvalSurface {
    let w = FRAC_1_SQRT_2;
    EvalSurface::nurbs(
        [1, 2], [vec![0.,0.,40.,40.], vec![0.,0.,0.,FRAC_PI_2,FRAC_PI_2,FRAC_PI_2]], [2, 3],
        vec![[1.,0.,0.,1.], [1.,0.,40.,1.], [w,w,0.,w], [w,w,40.*w,w], [0.,1.,0.,1.], [0.,1.,40.,1.]],
    )
}
