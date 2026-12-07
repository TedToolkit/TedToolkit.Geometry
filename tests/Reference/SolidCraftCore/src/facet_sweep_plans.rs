// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Observes exact straight prisms and grouped opening slabs.

use serde_json::{Value, json};
use solidcore::faceted_exchange::geometry::{Placement, ProfileExtrusion};
use solidcore::faceted_exchange::sweep::{Ring, Sweep, SweepRefusal, prism, slabs};

fn ring(value: &Ring) -> Value {
    match value {
        Ring::Circle { centre, radius, counter_clockwise } =>
            json!({"kind": "circle", "center": centre, "radius": radius, "ccw": counter_clockwise}),
        Ring::Polygon(points) => json!({"kind": "polygon", "corners": points}),
    }
}

fn sweep(value: &Sweep) -> Value {
    let regions = value.regions.iter()
        .map(|r| json!({"outer": ring(&r.outer), "holes": r.holes.iter().map(ring).collect::<Vec<_>>()}))
        .collect::<Vec<_>>();
    json!({"origin": value.frame.origin, "x": value.frame.x, "y": value.frame.y, "start": value.start, "end": value.end, "regions": regions})
}

fn input(e: &ProfileExtrusion<'_>) -> Value {
    json!({"outer": e.profile, "holes": e.holes, "direction": e.direction, "depth": e.depth_mm, "analytic": e.analytic_rings,
        "placement": {"origin": e.placement.origin, "x": e.placement.x_axis, "z": e.placement.z_axis}})
}

fn unpack(result: Result<Vec<Sweep>, SweepRefusal>) -> (Vec<Value>, String) {
    match result {
        Ok(plan) => (plan.iter().map(sweep).collect(), "None".to_string()),
        Err(kind) => (vec![], format!("{kind:?}")),
    }
}

fn host(key: &str, e: ProfileExtrusion<'_>, limit: f64, samples: usize) {
    let (plans, refusal) = unpack(prism(&e, limit, samples).map(|plan| vec![plan]));
    println!("record\t{key}\t{}", json!({"input": input(&e), "limit": limit, "samples": samples, "plans": plans, "refusal": refusal}));
}

fn opening(key: &str, e: ProfileExtrusion<'_>, openings: &[ProfileExtrusion<'_>]) {
    let samples = 12;
    let (plans, refusal) = unpack(slabs(&e, openings.iter().copied(), samples));
    let inputs = openings.iter().map(input).collect::<Vec<_>>();
    println!("record\t{key}\t{}", json!({"input": input(&e), "openings": inputs, "samples": samples, "plans": plans, "refusal": refusal}));
}

fn main() {
    let identity = Placement::default();
    let raw = [[0., 0.], [0., 4.], [6., 4.], [6., 0.], [0., 0.]];
    let blank = ProfileExtrusion { profile: &raw, holes: &[], analytic_rings: &[], depth_mm: 10., direction: [0., 0., 1.], placement: &identity };
    let orthogonalized = Placement { origin: [2., 3., 4.], x_axis: [2., 0., 0.7], z_axis: [0., 0., 3.] };
    let collapsed = Placement { x_axis: [0., 0., 1.], ..identity.clone() };
    let flat_line = [[0., 0.], [1., 0.], [2., 0.]];
    let oblique = ProfileExtrusion { direction: [1., 0., 1.], ..blank };
    host("orthogonalized-downward", ProfileExtrusion { direction: [0., 0., -2.], placement: &orthogonalized, ..blank }, 100., 12);
    host("outside-design", blank, 9.9, 12);
    host("on-design-limit", blank, 10., 12);
    host("oblique", oblique, 100., 12);
    host("zero-depth", ProfileExtrusion { depth_mm: 1e-6, ..blank }, 100., 12);
    host("invalid-frame", ProfileExtrusion { placement: &collapsed, ..blank }, 100., 12);
    host("zero-area", ProfileExtrusion { profile: &flat_line, ..blank }, 100., 12);

    let circle: Vec<_> = (0..12).map(|i| {
        let phase = std::f64::consts::TAU * f64::from(i) / 12.;
        [14. + 2. * phase.cos(), 20. + 2. * phase.sin()]
    }).collect();
    let exact = ProfileExtrusion { profile: &circle, analytic_rings: &[true], ..blank };
    host("analytic-circle", exact, 100., 12);
    host("same-points-without-provenance", ProfileExtrusion { analytic_rings: &[], ..exact }, 100., 12);
    host("wrong-circle-count", exact, 100., 13);
    let mut elliptical = circle.clone();
    elliptical[0][0] += 0.01;
    host("invalid-circle-sampling", ProfileExtrusion { profile: &elliptical, ..exact }, 100., 12);
    let small: Vec<_> = circle.iter().map(|[x, y]| [2. + (x-14.)/2., 2. + (y-20.)/2.]).collect();
    host("analytic-hole", ProfileExtrusion { holes: &[small, vec![[1., 1.], [1., 1.], [1., 1.]]], analytic_rings: &[false, true], ..blank }, 100., 12);

    let opposed = Placement { origin: [5., 0., 10.], z_axis: [0., 0., -1.], ..identity.clone() };
    let almost_through = Placement { origin: [0., 0., 0.0002], ..identity.clone() };
    let inset = Placement { origin: [0., 0., 1.], ..identity.clone() };
    let angled = Placement { origin: [6., 0., 3.], x_axis: [0., 1., 0.], z_axis: [1., 0., 0.] };
    opening("opposed-in-one-slab", blank, &[blank, ProfileExtrusion { placement: &opposed, ..blank }]);
    opening("flush-extension", blank, &[ProfileExtrusion { placement: &almost_through, depth_mm: 9.9996, ..blank }]);
    opening("distinct-slabs", blank, &[ProfileExtrusion { placement: &inset, depth_mm: 2., ..blank },
        ProfileExtrusion { placement: &angled, depth_mm: 3., ..blank }, blank]);
    opening("shallow-opening-omitted", blank, &[ProfileExtrusion { depth_mm: 1e-7, ..blank }]);
    opening("empty-slab-retained", blank, &[ProfileExtrusion { profile: &flat_line, ..blank }]);
    opening("oblique-opening-refusal", blank, &[blank, oblique]);
    opening("invalid-opening-frame", blank, &[blank, ProfileExtrusion { placement: &collapsed, ..blank }]);
}
