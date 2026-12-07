use std::{error::Error, f64::consts::TAU};

use solidcore::eval::SurfaceEval;
use solidcore::nurbs::n_sided::{NSidedRefusal, n_sided as certify_fan};
use solidcore_ops::{Error as OpsError, surface::{boundary, n_sided, ruled}};
use solidcore_record::brep::{Brep, Curve, Frame};

use super::{portable_sweep_faces::print_row, standalone_spline_construction::spline};

const QUAD: [[f64; 3]; 4] = [[0., 0., 0.], [10., 0., 0.], [10., 10., 5.], [0., 10., 0.]];

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let p = QUAD;
    emit_sheet("quad-lines", &boundary(&[line(p[0], p[1]), line(p[2], p[1]), line(p[2], p[3]), line(p[3], p[0])])?)?;
    let quad: Vec<_> = (0..4).map(|i| bulge(p[i], p[(i + 1) % 4], 1. + i as f64)).collect();
    emit_sheet("quad-splines", &boundary(&quad)?)?;

    let tri = [[0., 0., 0.], [40., 0., 0.], [20., 35., 0.]];
    let triangle: Vec<_> = (0..3).map(|i| bulge(tri[i], tri[(i + 1) % 3], 1.2)).collect();
    emit_sheet("triangle", &boundary(&triangle)?)?;
    let (x, y, z) = ([10., 0., 0.], [0., 10., 0.], [0., 0., 10.]);
    let arcs = [
        quarter(x, [10., 10., 0.], y),
        quarter(y, [0., 10., 10.], z),
        quarter(z, [10., 0., 10.], x),
    ];
    emit_sheet("octant", &boundary(&arcs)?)?;
    let (a, b) = (bulge([0., 0., 0.], [10., 0., 0.], 2.), line([0., 5., 3.], [10., 5., 8.]));
    emit_sheet("ruled", &ruled(&a, &b, false)?)?;
    emit_sheet("ruled-reversed", &ruled(&a, &b, true)?)?;
    let first = Curve::Spline {
        knots: vec![0., 0., 0., 0.4, 1., 1., 1.],
        points: vec![[0., 0., 0.], [1., 2., 0.], [3., -1., 0.], [5., 0., 0.]],
    };
    let last = Curve::Spline {
        knots: vec![0., 0., 0., 0.4004, 1., 1., 1.],
        points: vec![[2., 0., 5.], [2., 1., 5.], [5., 2., 5.], [6., 0., 5.]],
    };
    emit_sheet("ruled-distinct-knots", &ruled(&first, &last, false)?)?;
    emit_sheet("quad-small-gap", &boundary(&[
        line(p[1], p[0]), line([10.000001, 0., 0.], p[2]), line(p[2], p[3]), line(p[3], p[0]),
    ])?)?;

    for (key, count, offset, curved) in [
        ("fan-flat", 5, [0.; 3], false),
        ("fan-saddle", 5, [0.; 3], true),
        ("fan-translated", 5, [2e5, -3e5, 4e5], true),
        ("fan-triangle", 3, [0.; 3], false),
    ] {
        let (records, kernels) = fan_curves(count, offset, curved)?;
        let (sheet, bound) = n_sided(&records).map_err(|e| format!("{key}: {e:?}"))?;
        let fill = certify_fan(&kernels, 1e-5)?.map_err(|e| format!("{key}: {e:?}"))?;
        emit_sheet(key, &sheet)?;
        print_row(&format!("boundary-{key}-certificate"), [bound, fill.bound, fill.joins]);
    }
    let (_, flat) = fan_curves(5, [0.; 3], false)?;
    let mut equal = flat.clone();
    let p = flat[0].ends()?;
    equal[0] = spline(1, &[[p.start.x, p.start.y, p.start.z], [p.end.x, p.end.y, p.end.z]], &[0., 0., 1., 1.], &[2., 2.])?;
    print_row("boundary-fan-kernel-checks", [
        flag(certify_fan(&equal, 1e-5)?.is_ok()),
        flag(matches!(certify_fan(&flat, 1e-16)?, Err(NSidedRefusal::PastTolerance { .. }))),
        flag(certify_fan(&flat, 0.).is_err()),
        flag(certify_fan(&flat[..2], 1e-5).is_err()),
    ]);

    let p = QUAD;
    let gapped = [line(p[0], p[1]), line(p[1], p[2]), line(p[2], [0., 10., 1.]), line(p[3], p[0])];
    let open = [line(p[0], p[1]), line(p[1], p[2]), line(p[2], p[3]), line(p[3], [0., 2., 0.])];
    let mut refusals = Vec::new();
    for sides in [&gapped, &open] {
        if let Err(OpsError::BoundaryGap { join, gap }) = boundary(sides) {
            refusals.extend([join as f64, gap]);
        } else {
            return Err("expected a boundary join diagnostic".into());
        }
    }
    let circle = Curve::Circle {
        frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] },
        radius: 5.,
    };
    let (mut five, _) = fan_curves(5, [0.; 3], false)?;
    let a = [10., 0., 0.];
    let b = [10. * (TAU / 5.).cos(), 10. * (TAU / 5.).sin(), 0.];
    five[0] = Curve::RationalSpline {
        knots: vec![0., 0., 1., 1.],
        homogeneous: vec![[a[0], a[1], a[2], 1.], [2. * b[0], 2. * b[1], 2. * b[2], 2.]],
    };
    refusals.extend([
        flag(boundary(&gapped[..2]).is_err()), flag(ruled(&circle, &gapped[0], false).is_err()),
        flag(matches!(n_sided(&five), Err(OpsError::Unsupported(_)))),
    ]);
    print_row("boundary-sheet-refusals", refusals);
    Ok(())
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn bulge(a: [f64; 3], b: [f64; 3], up: f64) -> Curve {
    Curve::Spline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        points: vec![a, [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5 + up], b],
    }
}

fn quarter(a: [f64; 3], corner: [f64; 3], b: [f64; 3]) -> Curve {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    Curve::RationalSpline {
        knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[a[0], a[1], a[2], 1.], [corner[0] * w, corner[1] * w, corner[2] * w, w], [b[0], b[1], b[2], 1.]],
    }
}

fn fan_curves(count: usize, offset: [f64; 3], curved: bool)
    -> Result<(Vec<Curve>, Vec<solidcore::nurbs::b_spline_curve::BSplineCurve>), Box<dyn Error>>
{
    let height = |x, y| if curved { x * y / 50. } else { 0. };
    let p: Vec<[f64; 2]> = (0..count).map(|i| {
        let t = TAU * i as f64 / count as f64;
        [10. * t.cos(), 10. * t.sin()]
    }).collect();
    let mut records = Vec::new();
    let mut kernels = Vec::new();
    for i in 0..count {
        let [ax, ay] = p[i];
        let [bx, by] = p[(i + 1) % count];
        let at = |t| {
            let (x, y) = (ax + t * (bx - ax), ay + t * (by - ay));
            [x + offset[0], y + offset[1], height(x, y) + offset[2]]
        };
        let [a, b] = [[ax + offset[0], ay + offset[1], height(ax, ay) + offset[2]],
            [bx + offset[0], by + offset[1], height(bx, by) + offset[2]]];
        if curved {
            let points = vec![a, at(1. / 3.), at(2. / 3.), b];
            let knots = vec![0., 0., 0., 0., 1., 1., 1., 1.];
            kernels.push(spline(3, &points, &knots, &[])?);
            records.push(Curve::Spline { knots, points });
        } else {
            kernels.push(spline(1, &[a, b], &[0., 0., 1., 1.], &[])?);
            records.push(line(a, b));
        }
    }
    Ok((records, kernels))
}

fn flag(test: bool) -> f64 { u8::from(test) as f64 }

fn emit_sheet(key: &str, sheet: &Brep) -> Result<(), Box<dyn Error>> {
    let edge_count = |uses| sheet.edges.iter().filter(|e| e.uses.len() == uses).count() as f64;
    let mut row = vec![sheet.faces.len() as f64, sheet.edges.len() as f64, sheet.vertices.len() as f64, edge_count(1), edge_count(2)];
    for face in &sheet.faces {
        let surface = face.nurbs.as_ref().unwrap_or(&face.surface);
        let eval = SurfaceEval::new(&solidcore_convert::surface(surface)?)?;
        let [[u0, u1], [v0, v1]] = face.domain;
        row.extend([u0, v0, u1, v1]);
        for (u, v) in [(0., 0.), (1., 0.), (0., 1.), (1., 1.), (0.37, 0.62), (0.6, 0.3), (0.5, 0.5), (0., 0.5), (0.5, 1.)] {
            let p = eval.point([u0 + u * (u1 - u0), v0 + v * (v1 - v0)]).ok_or("a sheet sample could not be evaluated")?;
            row.extend([p.x, p.y, p.z]);
        }
    }
    print_row(&format!("boundary-{key}"), row);
    Ok(())
}
