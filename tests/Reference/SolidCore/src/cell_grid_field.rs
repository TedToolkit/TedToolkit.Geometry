use solidcore_ops::cell_grid as g;
use solidcore_record::cell_grid::{CellGridSpec, CellKind, CellShape, Clip, DotGrid};
use solidcore_record::{Loop2, Seg2, Vec2};

pub(super) fn run() {
    let square = CellGridSpec { shape: CellShape::Square, size: 2., web: 1., clip: Clip::Whole, ..g::default_spec() };
    let field = rect(-4., -4., 7., 5.);
    write("whole-rectangle", &[field.clone()], square);
    write("whole-margin", &[field], CellGridSpec { margin: 0.25, ..square });

    let nested = [Loop2::circle(v(0., 0.), 3.25), rect(-11., -8., 10., 9.), rect(-6., -5., 6., 5.)];
    let tilted = CellGridSpec { angle: 0.17, anchor: v(0.75, -0.5), size: 2., web: 0.75, clip: Clip::Whole, ..g::default_spec() };
    write("whole-nested", &nested, tilted);
    write("whole-circle-margin", &[Loop2::circle(v(0.25, 0.), 6.)], CellGridSpec {
        shape: CellShape::Circle, dot_grid: DotGrid::Square, size: 2., web: 0.5, margin: 0.4, ..square
    });

    let free = CellGridSpec { size: 5., web: 5., clip: Clip::Free, ..square };
    write("free-hole", &[rect(-4., -4., 4.25, 4.5), Loop2::circle(v(0., 0.), 1.)], free);
    write("free-split", &[rect(-4., -4.5, 4., 4.5), rect(-0.65, -4., 0.5, 4.)], free);
    write("free-circle-circle", &[Loop2::circle(v(1., 0.6), 2.3)], CellGridSpec { shape: CellShape::Circle, ..free });
    write("free-square-circle", &[Loop2::circle(v(1., 0.6), 2.3)], free);
    write("free-conic", &[Loop2 { segs: vec![
        Seg2::Line { a: v(-3., -2.), b: v(3., -2.) },
        Seg2::Line { a: v(3., -2.), b: v(3., 0.) },
        Seg2::Conic { a: v(3., 0.), apex: v(0., 3.2), b: v(-3., 0.), w: 0.8 },
        Seg2::Line { a: v(-3., 0.), b: v(-3., -2.) },
    ] }], free);
    write("whole-keepout", &[rect(-4., -4., 4.25, 4.5), Loop2::circle(v(0., 0.), 1.)],
        CellGridSpec { keepout_clip: Some(Clip::Whole), ..free });
    write("whole-default-round", &[rect(-4., -4., 4., 4.)], CellGridSpec {
        shape: CellShape::Circle, size: 2., web: 0.5, ..g::default_spec()
    });
    write("empty", &[], square);
    let open = Loop2 { segs: vec![Seg2::Line { a: v(0., 0.), b: v(3., 1.) }] };
    let collapsed = Loop2 { segs: vec![Seg2::Line { a: v(0., 0.), b: v(0., 0.) }] };
    super::row("cell-field-refusals", [
        g::plan_cell_grid(&[open], &square).is_err(),
        g::plan_cell_grid(&[collapsed], &square).is_err(),
        g::plan_cell_grid(&[rect(-1000., -1000., 1000., 1000.)], &square).is_err(),
    ].map(f64::from));
    snap_fixtures();
}

fn write(name: &str, field: &[Loop2], spec: CellGridSpec) {
    let plan = g::plan_cell_grid(field, &spec).unwrap();
    let mut values = vec![plan.cells.len() as f64, plan.whole as f64, plan.partial as f64, plan.open_area, plan.warnings.len() as f64];
    if name.starts_with("snap-") {
        values.push(plan.fallback as f64);
    }
    for cell in plan.cells {
        let kind = match cell.kind {
            CellKind::Whole => 0., CellKind::Free => 1., CellKind::Exact => 2., CellKind::Fallback => 3.,
        };
        values.extend([cell.i as f64, cell.j as f64, kind, cell.center.x, cell.center.y, cell.area, cell.loops.len() as f64]);
        for lp in cell.loops {
            values.push(lp.segs.len() as f64);
            for seg in lp.segs {
                values.extend(match seg {
                    Seg2::Line { a, b } => [0., a.x, a.y, b.x, b.y, 0.],
                    Seg2::Arc { center, radius, start, sweep } => [1., center.x, center.y, radius, start, sweep],
                    _ => panic!("cell plan returned a non-analytic boundary"),
                });
            }
        }
    }
    super::row(&format!("cell-field-{name}"), values);
}

fn snap_fixtures() {
    let hex = g::default_spec();
    let sqrt3 = 1.732_050_807_568_877_2;
    let r = 5. / sqrt3;
    let pitch = 6.2;
    let h = pitch * sqrt3 / 2.;
    let x1 = 4. * h + r / 2.;
    let y1 = 4. * pitch;
    write("snap-aligned", &[rect(-r / 2., 0., x1, y1)], hex);
    write("snap-outset", &[rect(-r / 2. - 0.5, -0.5, x1 + 0.5, y1 + 0.5)], hex);
    write("snap-inset", &[rect(0.3, 0.2, 40.1, 38.7)], CellGridSpec { snap_inset: 2, ..hex });
    write("snap-collapsed", &[rect(0.5, 0.5, 20., 2.5)], hex);
    let stepped = Loop2::polygon(&[v(-6., 0.), v(6., 0.), v(6., 8.), v(-6.3, 8.), v(-6.3, 4.), v(-6., 4.)]);
    write("snap-merged-step", &[rect(-30., -20., 30., 20.), stepped], hex);

    let hole = Loop2 {
        segs: vec![
            Seg2::Arc { center: v(10., 10.), radius: 6., start: 0., sweep: std::f64::consts::PI },
            Seg2::Arc { center: v(10., 10.), radius: 6., start: std::f64::consts::PI, sweep: std::f64::consts::PI },
        ],
    };
    let bounds = [rect(-15., -12., 25., 25.), hole];
    write("snap-round-hole", &bounds, hex);
    write("snap-mixed", &bounds, CellGridSpec { keepout_clip: Some(Clip::Free), ..hex });
    write("snap-square", &[Loop2::polygon(&[v(-1., -3.), v(11.25, -3.), v(16.2, 1.95), v(6., 12.15), v(-1., 5.15)])],
        CellGridSpec { shape: CellShape::Square, size: 3., web: 0.9, ..hex });
    let tr = 2.5 + 9.3;
    write("snap-triangle", &[Loop2::polygon(&[v(-sqrt3 * tr, -tr), v(sqrt3 * tr, -tr), v(0., 2. * tr)])],
        CellGridSpec { shape: CellShape::Triangle, ..hex });

    let [cx, radius] = [-39.5, 7.1];
    let y = (radius * radius - 36_f64).sqrt();
    let a = y.atan2(-6.);
    let notched = Loop2 {
        segs: vec![
            Seg2::Line { a: v(-45.5, -24.5), b: v(47.5, -24.5) },
            Seg2::Line { a: v(47.5, -24.5), b: v(47.5, 24.5) },
            Seg2::Line { a: v(47.5, 24.5), b: v(-45.5, 24.5) },
            Seg2::Line { a: v(-45.5, 24.5), b: v(-45.5, y) },
            Seg2::Arc { center: v(cx, 0.), radius, start: a, sweep: -2. * a },
            Seg2::Line { a: v(-45.5, -y), b: v(-45.5, -24.5) },
        ],
    };
    let turned = CellGridSpec { size: 10., web: 2., angle: std::f64::consts::FRAC_PI_2, ..hex };
    write("snap-notched", &[notched.clone()], turned);
    let cubic_hole = Loop2 { segs: vec![
        Seg2::Cubic { p0: v(6., 0.), p1: v(6., 6.), p2: v(14., 6.), p3: v(14., 0.) },
        Seg2::Cubic { p0: v(14., 0.), p1: v(14., -6.), p2: v(6., -6.), p3: v(6., 0.) },
    ] };
    write("snap-cubic-hole", &[notched, cubic_hole], turned);
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 {
    Loop2::polygon(&[v(x0, y0), v(x1, y0), v(x1, y1), v(x0, y1)])
}

fn v(x: f64, y: f64) -> Vec2 { Vec2::new(x, y) }
