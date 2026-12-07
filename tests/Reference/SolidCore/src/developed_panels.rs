use std::f64::consts::{FRAC_PI_6, TAU};

use solidcore_ops::develop::{PanelRefusal, Refusal, develop, fold};
use solidcore_record::{Loop2, Region2, Seg2, Vec2, develop::{EdgeFrom, Panel, Rigid2, Rigid3, Sheet, Surface}};

pub(super) fn run() {
    let curved_region = Region2 {
        outer: polygon(&[[0., 0.], [8., 0.], [8., 1.4], [0., 1.4]]),
        holes: vec![Loop2 { segs: vec![Seg2::Arc {
            center: Vec2::new(3., 0.7), radius: 0.25, start: 0., sweep: -TAU,
        }] }],
    };
    capture("plane", Surface::Plane, curved_region.clone(), Vec2::new(4.2, 1.1));
    capture("cylinder-out", Surface::Cylinder { radius: 5., material_inward: false },
        curved_region.clone(), Vec2::new(4.2, 1.1));
    capture("cylinder-in", Surface::Cylinder { radius: 5., material_inward: true },
        curved_region.clone(), Vec2::new(4.2, 1.1));
    capture("cone", Surface::Cone { half_angle: FRAC_PI_6, material_inward: false },
        Region2 { outer: polygon(&[[100., 0.], [200., 1.], [100., 1.]]), holes: vec![] },
        Vec2::new(120., 0.7));
    curved_cone_hole();

    let cone = Surface::Cone { half_angle: FRAC_PI_6, material_inward: true };
    let ordinary = curved_region;
    let small = Region2 { outer: polygon(&[[1., 0.], [4., 0.], [4., 1.], [1., 1.]]), holes: vec![] };
    let oversize = Region2 { outer: polygon(&[[100., 0.], [200., 1e8], [100., 1e8]]), holes: vec![] };
    let fail = |surface, region, why| {
        f64::from(matches!(develop(&sheet(surface, region), &[(0, Rigid2::IDENTITY)]),
            Err(Refusal::Panel { panel: 0, why: actual }) if actual == why))
    };
    super::row("developed-panel-refusals", [
        fail(Surface::Cylinder { radius: 1., material_inward: true }, ordinary.clone(), PanelRefusal::RollRadius),
        fail(Surface::Cone { half_angle: 0., material_inward: false }, ordinary, PanelRefusal::ConeHalfAngle),
        fail(cone.clone(), small, PanelRefusal::ConeApex),
        fail(cone, oversize, PanelRefusal::ConeSpiral),
    ]);
}

fn sheet(surface: Surface, region: Region2) -> Sheet {
    Sheet { thickness: 2., k_factor: 0.2, panels: vec![Panel { name: "panel".into(), surface, region }], ..Sheet::default() }
}

fn capture(name: &str, surface: Surface, region: Region2, q: Vec2) {
    let sheet = sheet(surface, region);
    let dev = develop(&sheet, &[(0, Rigid2::IDENTITY)]).unwrap();
    let fold = fold(&sheet, &dev, &[Rigid3::IDENTITY]).unwrap();
    let panel = dev.panels[0].as_ref().unwrap();
    let f = fold.flat_point(0, q).unwrap();
    let inv = fold.param(0, f).unwrap();
    let p = fold.surface_point(0, q, 0.75).unwrap();
    let mut row = vec![f.x, f.y, inv.x, inv.y, p.x, p.y, p.z, (1 + panel.region.holes.len()) as f64];
    for (lp, origins) in std::iter::once(&panel.region.outer).chain(&panel.region.holes).zip(&panel.origins) {
        row.push(lp.segs.len() as f64);
        for (seg, from) in lp.segs.iter().zip(origins) {
            let kind = match seg {
                Seg2::Line { .. } => 0.,
                Seg2::Arc { .. } => 1.,
                Seg2::Conic { .. } => 2.,
                Seg2::Cubic { .. } | Seg2::Bezier { .. } => 3.,
            };
            row.push(kind);
            let EdgeFrom::Own(index) = from else { panic!("no joint on an isolated panel") };
            row.push(*index as f64);
            let curve = solidcore_convert::seg2(seg);
            for t in [0., 0.5, 1.] {
                let p = curve.point_at(t);
                row.extend([p.x, p.y]);
            }
        }
    }
    super::row(&format!("developed-panel-{name}"), row);
}

fn polygon(points: &[[f64; 2]]) -> Loop2 {
    let at = |i| { let [x, y] = points[i]; Vec2::new(x, y) };
    Loop2 { segs: (0..points.len()).map(|i| Seg2::Line { a: at(i), b: at((i + 1) % points.len()) }).collect() }
}

fn curved_cone_hole() {
    let region = Region2 {
        outer: polygon(&[[100., 0.], [130., 0.], [130., 1.4], [100., 1.4]]),
        holes: vec![Loop2 { segs: vec![Seg2::Arc {
            center: Vec2::new(110., 0.7), radius: 0.05, start: 0., sweep: -TAU,
        }] }],
    };
    let sheet = sheet(Surface::Cone { half_angle: FRAC_PI_6, material_inward: false }, region);
    let dev = develop(&sheet, &[(0, Rigid2::IDENTITY)]).unwrap();
    let panel = dev.panels[0].as_ref().unwrap();
    let segments = &panel.region.holes[0].segs;
    let length = segments.len();
    let mut row = vec![length as f64,
        f64::from(panel.origins[1].iter().all(|from| *from == EdgeFrom::Own(0)))];
    for index in [0, length / 4, length / 2, length * 3 / 4, length - 1] {
        let Seg2::Line { a, b } = segments[index] else { panic!("expected a chord") };
        row.extend([index as f64, a.x, a.y, b.x, b.y]);
    }
    super::row("developed-panel-cone-hole", row);
}
