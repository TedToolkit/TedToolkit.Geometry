use solidcore_ops::hatch::{Mark, dot_region, generate};
use solidcore_record::hatch::{Family, Pattern};
use solidcore_record::{Loop2, Region2, Seg2, Vec2};
use std::f64::consts::TAU;

pub(super) fn run() {
    let rectangle = polygon(&[(0., 0.), (8., 0.), (8., 6.), (0., 6.)]);
    let hole = polygon(&[(2., 2.), (5., 2.), (5., 4.), (2., 4.)]);
    let pocket = Region2 { outer: rectangle.clone(), holes: vec![hole] };
    let concave = Region2 {
        outer: polygon(&[(0., 0.), (8., 0.), (8., 6.), (5., 6.), (4., 3.), (3., 6.), (0., 6.)]),
        holes: vec![],
    };
    let disk = Region2 { outer: circle(4.), holes: vec![] };
    let annulus = Region2 { outer: circle(4.), holes: vec![circle(2.)] };
    write("polygon", family(1., 0., &[]), &pocket);
    write("reflex-vertex", family(1., 0., &[]), &concave);
    write("signed-phase", family(-1., 0.5, &[0., 1., -1., 0.]), &pocket);
    write("gaps-only", family(1., 0., &[-1.]), &pocket);
    write("disk", family(1., 0., &[]), &disk);
    write("annulus", family(1., 0., &[]), &annulus);
    write("annulus-dots", family(2., 0., &[0., -1.]), &annulus);
    let mut oblique = family(0.8, 0.5, &[0.75, -0.5, 0.]);
    oblique.families[0].angle = 0.4;
    oblique.families[0].origin = Vec2::new(0.3, 0.7);
    write("oblique", oblique, &pocket);

    let touching = Region2 {
        outer: rectangle,
        holes: vec![polygon(&[(0., 2.), (2., 2.), (2., 4.), (0., 4.)])],
    };
    let crossed = Region2 {
        outer: polygon(&[(0., 0.), (4., 4.), (0., 4.), (4., 0.)]),
        holes: vec![],
    };
    super::row("hatch-invalid", [
        generate(&family(1., 0., &[]), &touching).is_err(),
        generate(&family(1., 0., &[]), &crossed).is_err(),
        generate(&family(0.0001, 0., &[]), &pocket).is_err(),
        generate(&family(1., 0., &[0., 0.]), &pocket).is_err(),
        generate(&family(1., 0., &[1., -2f64.powi(-140)]), &pocket).is_err(),
        generate(&family(1., 0., &[0.0001]), &pocket).is_err(),
    ].map(f64::from));
    let dot = dot_region(Vec2::new(2., 3.), 0.4).unwrap();
    let Seg2::Arc { center, radius, .. } = dot.outer.segs[0] else { panic!("expected circle") };
    super::row("hatch-presets-dot", Pattern::lines_45().families.iter()
        .chain(&Pattern::cross_hatch().families)
        .flat_map(|f| [f.angle, f.origin.x, f.origin.y, f.delta_x, f.delta_y, f.dashes.len() as f64])
        .chain([center.x, center.y, radius, f64::from(dot_region(Vec2::new(1e12, 1e12), 1e-10).is_none())]));
}

fn write(name: &str, pattern: Pattern, region: &Region2) {
    let marks = generate(&pattern, region).unwrap_or_else(|error| panic!("{name}: {error}"));
    super::row(&format!("hatch-{name}"), std::iter::once(marks.len() as f64).chain(
        marks.into_iter().flat_map(|mark| match mark {
            Mark::Line { a, b } => [0., a.x, a.y, b.x, b.y],
            Mark::Dot { at } => [1., at.x, at.y, at.x, at.y],
        })));
}

fn family(normal_step: f64, phase_step: f64, dashes: &[f64]) -> Pattern {
    Pattern {
        name: "fixture".into(),
        description: String::new(),
        families: vec![Family {
            angle: 0., origin: Vec2::ZERO, delta_x: phase_step, delta_y: normal_step, dashes: dashes.to_vec(),
        }],
    }
}

fn polygon(vertices: &[(f64, f64)]) -> Loop2 {
    let points: Vec<_> = vertices.iter().map(|&(x, y)| Vec2::new(x, y)).collect();
    Loop2 { segs: points.iter().zip(points.iter().cycle().skip(1))
        .map(|(&a, &b)| Seg2::Line { a, b }).collect() }
}

fn circle(radius: f64) -> Loop2 {
    Loop2 { segs: vec![Seg2::Arc { center: Vec2::ZERO, radius, start: 0., sweep: TAU }] }
}
