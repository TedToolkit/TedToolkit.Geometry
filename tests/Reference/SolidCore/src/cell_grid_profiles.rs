use solidcore_ops::{cell_grid as grid, prism};
use solidcore_record::cell_grid::{CellGridSpec, CellKind, CellShape, Clip, DotGrid, GridCell};
use solidcore_record::{Loop2, Region2, Seg2, Vec2};

pub(super) fn run() {
    profiles();
    lattices();
}

fn profiles() {
    let points = [v(1., 1.), v(3., 1.), v(5., 4.), v(0., 2.), v(10., 10.)];
    let polygon = Loop2::polygon(&[v(0., 0.), v(5., 0.), v(5., 4.), v(0., 4.)]);
    let circle = Loop2::circle(v(2., 1.), 3.);
    for (name, weight) in [("ellipse", 0.25), ("parabola", 1.), ("hyperbola", 2.5)] {
        let profile = Loop2 {
            segs: vec![
                Seg2::Line { a: v(0., 0.), b: v(5., 0.) },
                Seg2::Cubic { p0: v(5., 0.), p1: v(6., 1.), p2: v(6., 2.), p3: v(5., 3.) },
                Seg2::Conic { a: v(5., 3.), apex: v(2.5, 4.5), b: v(0., 3.), w: weight },
                Seg2::Line { a: v(0., 3.), b: v(0., 0.) },
            ],
        };
        profile_row(name, &profile, &points);
    }
    profile_row("polygon", &polygon, &points);
    profile_row("circle", &circle, &points);
    let p = std::array::from_fn(|i| v(9. - i as f64, 2. + (i % 3) as f64));
    let degree_nine = Loop2 {
        segs: vec![
            Seg2::Line { a: v(0., 0.), b: v(9., 0.) },
            Seg2::Line { a: v(9., 0.), b: p[0] },
            Seg2::Bezier { n: 9, p },
            Seg2::Line { a: p[9], b: v(0., 0.) },
        ],
    };
    profile_row("degree-nine", &degree_nine, &points);

    let reversed = |lp: Loop2| solidcore_convert::record_loop2(&solidcore_convert::loop2(&lp).reversed());
    let large_hole = reversed(Loop2::circle(v(0., 0.), 6.));
    let island = Loop2::circle(v(0., 0.), 3.);
    let small_hole = reversed(Loop2::circle(v(0., 0.), 1.));
    let outer = Loop2::circle(v(0., 0.), 10.);
    let cell = |loops| GridCell { i: 0, j: 0, kind: CellKind::Free, center: Vec2::ZERO, loops, area: 0. };
    let regions = grid::cell_regions(&cell(vec![large_hole.clone(), island, small_hole, outer])).unwrap();
    super::row("profile-grouping", regions.iter().flat_map(|r| [r.holes.len() as f64, prism::region_area(r).unwrap().value]));
    super::row("profile-refusals", [
        f64::from(grid::cell_regions(&cell(vec![large_hole])).is_err()),
        f64::from(grid::cell_regions(&cell(vec![Loop2 { segs: vec![] }])).is_err()),
        f64::from(prism::region_area(&Region2 {
            outer: Loop2 { segs: vec![Seg2::Conic { a: v(0., 0.), apex: v(1., 2.), b: v(2., 0.), w: 0. }] },
            holes: vec![],
        }).is_err()),
    ]);
}

fn profile_row(name: &str, profile: &Loop2, samples: &[Vec2]) {
    let kernel = solidcore_convert::loop2(profile);
    let area = prism::region_area(&Region2 { outer: profile.clone(), holes: vec![] }).unwrap();
    let reverse = kernel.reversed().signed_area().unwrap();
    let contains = samples.iter().map(|&point| match prism::loop_holds(profile, point) {
        Some(true) => 1., Some(false) => 0., None => -1.,
    });
    let mut row = vec![area.value, area.bound, reverse.value, reverse.bound, f64::from(kernel.is_closed(1e-12))];
    row.extend(contains);
    row.push(kernel.segs.len() as f64);
    for s in &kernel.segs {
        row.extend([s.start().x, s.start().y, s.end().x, s.end().y, s.point_at(0.3).x, s.point_at(0.3).y]);
        let spans = s.spans().unwrap();
        row.push(spans.len() as f64);
        for span in spans {
            row.push(span.len() as f64);
            row.extend(span.into_iter().flatten());
        }
    }
    super::row(&format!("profile-{name}"), row);
}

fn lattices() {
    let field = [Loop2::polygon(&[v(-100., -100.), v(100., -100.), v(100., 100.), v(-100., 100.)])];
    for (name, shape, dot_grid, sides) in [
        ("hexagon", CellShape::Hexagon, DotGrid::Hexagonal, 8),
        ("square", CellShape::Square, DotGrid::Hexagonal, 8),
        ("triangle", CellShape::Triangle, DotGrid::Hexagonal, 8),
        ("hex-circles", CellShape::Circle, DotGrid::Hexagonal, 8),
        ("square-circles", CellShape::Circle, DotGrid::Square, 8),
        ("pentagons", CellShape::Polygon, DotGrid::Hexagonal, 5),
        ("heptagons", CellShape::Polygon, DotGrid::Square, 7),
    ] {
        let spec = CellGridSpec { shape, sides, dot_grid, size: 4.2, web: 0.75, angle: 0.23,
            anchor: v(1.25, -3.5), clip: Clip::Whole, ..grid::default_spec() };
        let plan = grid::plan_cell_grid(&field, &spec).unwrap();
        let mut data = Vec::new();
        for (i, j) in [(-2, 1), (-2, 2)] {
            let point = grid::cell_center(&spec, i, j).unwrap();
            let cell = plan.cells.iter().find(|c| c.i == i && c.j == j).unwrap();
            assert_eq!(cell.kind, CellKind::Whole, "{name}");
            assert_eq!(cell.center, point, "{name}");
            assert_eq!(cell.loops.len(), 1, "{name}");
            data.extend([point.x, point.y, cell.area, cell.loops[0].segs.len() as f64]);
            for s in &cell.loops[0].segs {
                data.extend(match *s {
                    Seg2::Line { a, b } => [0., a.x, a.y, b.x, b.y, 0.],
                    Seg2::Arc { center, radius, start, sweep } => [1., center.x, center.y, radius, start, sweep],
                    _ => unreachable!(),
                });
            }
        }
        super::row(&format!("cell-lattice-{name}"), data);
    }
    let defaults = grid::default_spec();
    let large = grid::cell_center(&defaults, i64::MIN, i64::MAX).unwrap();
    super::row("cell-lattice-defaults", [defaults.size, defaults.web, defaults.sides as f64, large.x, large.y]);
    super::row("cell-lattice-refusals", [
        CellGridSpec { size: 0.0001, ..defaults },
        CellGridSpec { angle: f64::NAN, ..defaults },
        CellGridSpec { shape: CellShape::Polygon, sides: 2, ..defaults },
        CellGridSpec { clip: Clip::Free, snap_inset: 1, ..defaults },
        CellGridSpec { margin: 1., clip: Clip::Whole, keepout_clip: Some(Clip::Snap), ..defaults },
        CellGridSpec { shape: CellShape::Circle, sides: 0, ..defaults },
    ].map(|spec| f64::from(grid::cell_center(&spec, 0, 0).is_err())));
}

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}
