// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// A portable version of the developed bracket in SolidCore's perforation tests.

use solidcore_ops::develop::{Fold, develop, fold};
use solidcore_record::{
    Loop2, Region2, Vec2,
    develop::{Anchor, Bend, Datum, Development, Joint, JointKind, Panel, Relief, Rigid2, Rigid3, Sheet, Tail, ZoneEnds},
};

pub fn bracket(toward_material: bool, k_factor: f64, root: Rigid3) -> (Development, Fold) {
    bracket_at(toward_material, k_factor, root, Rigid2::IDENTITY)
}

pub fn bracket_at(toward_material: bool, k_factor: f64, root: Rigid3, placement: Rigid2) -> (Development, Fold) {
    let v = Vec2::new;
    let rect = |y0, y1| Region2 {
        outer: Loop2::polygon(&[v(0., y0), v(100., y0), v(100., y1), v(0., y1)]),
        holes: vec![],
    };
    let span = (0., 100.);
    let sheet = Sheet {
        thickness: 2., k_factor,
        panels: vec![
            Panel { region: rect(0., 60.), ..Panel::default() },
            Panel { region: rect(-20., 0.), ..Panel::default() },
        ],
        joints: vec![Joint {
            a: Anchor { panel: 0, origin: v(0., 0.), dir: v(1., 0.) },
            b: Anchor { panel: 1, origin: v(0., 0.), dir: v(1., 0.) },
            kind: JointKind::Bend(Bend { angle: std::f64::consts::FRAC_PI_2, radius: 2.,
                toward_material, datum: Datum::Sharp, length: 100., ends: ZoneEnds { near: span, far: span },
                tails: (Tail::Keep, Tail::Trim), relief: (Relief::None, Relief::None) }),
        }],
        ..Sheet::default()
    };
    let flat = develop(&sheet, &[(0, placement)]).unwrap();
    let folded = fold(&sheet, &flat, &[root]).unwrap();
    (flat, folded)
}
