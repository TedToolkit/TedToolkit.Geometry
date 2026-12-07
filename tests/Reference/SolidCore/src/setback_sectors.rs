// Observations from the pinned dense and streamed convexity constraints.
use super::{Net, Tensor};
use super::certify::{AffinePatch, affine_net, certified_convex};
use super::convexity::{GRAPH_DIRECTIONS, SectorRows, patch_curvatures, sector_conditions, sector_pieces, sector_rows};
use super::qp::{QpOutcome, QpRows, QpStats, dual_qp_source};
use solidcore::math::{PI, Vec3};
use std::error::Error;

pub(crate) fn run() -> Result<(), Box<dyn Error>> {
    substitution()?;
    stable_slots()?;
    threshold()?;
    scans()?;
    bump()?;
    Ok(())
}

fn substitution() -> Result<(), Box<dyn Error>> {
    let fixed = [constant(1, 0, 1.), constant(0, 2, -2.), constant(0, 0, 4.)];
    let free = [
        vec![constant(0, 0, 2.), constant(1, 0, 5.)],
        vec![constant(0, 1, -3.), constant(0, 0, 4.)],
        vec![constant(0, 0, 7.), constant(0, 2, -6.)],
    ];
    let prepared = sector_pieces(&[2, 0], &fixed, &free, 0., &[0.25, 99., -0.5],
        &[vec![2., 0., -1.], vec![-3., 0., 0.]], 2)?;
    let mut values = vec![prepared.scale, prepared.theta.len() as f64];
    values.extend(prepared.theta);
    for component in prepared.pc0.iter().chain(&prepared.pcf) {
        values.push(component.len() as f64);
        values.extend([component[0].p as f64, component[0].q as f64]);
        values.extend(component.iter().flat_map(|piece| piece.c.iter().copied()));
    }
    emit("substitution", &values);
    Ok(())
}

fn stable_slots() -> Result<(), Box<dyn Error>> {
    let mut rows = SectorRows::new(1);
    for _ in 0..2 {
        let (fixed, free) = slot_patch();
        rows.add_patch(&[0., PI / 2., PI], 1., 1., 1e-12, fixed, free)?;
    }
    let mut values = vec![rows.slot_count() as f64];
    let mut scratch = Vec::new();
    for slot in 0..rows.slot_count() {
        let bound = rows.row(slot, &mut scratch)?;
        values.push(u8::from(bound.is_some()) as f64);
        if let Some(bound) = bound {
            values.extend([scratch[0], bound]);
        }
    }
    emit("stable-slots", &values);
    Ok(())
}

fn threshold() -> Result<(), Box<dyn Error>> {
    let scale = 1.7;
    let inside = 1e-12 * 13.25 * scale;
    let threshold: f64 = 1e-11 * scale;
    let mut values = Vec::new();
    for magnitude in [threshold, f64::from_bits(threshold.to_bits() + 1), 0.125] {
        let mut rows = SectorRows::new(1);
        rows.add_patch(&[0., PI], -1., scale, inside,
            vec![scalar(-0.37), scalar(0.), scalar(0.)], vec![scalar(magnitude), scalar(0.), scalar(0.)])?;
        let mut scratch = Vec::new();
        let bound = rows.row(0, &mut scratch)?;
        values.push(u8::from(bound.is_some()) as f64);
        if let Some(bound) = bound {
            values.extend([scratch[0], bound]);
        }
    }
    emit("threshold", &values);
    Ok(())
}

fn scans() -> Result<(), Box<dyn Error>> {
    let theta: Vec<_> = (0..=GRAPH_DIRECTIONS).map(|i| PI * i as f64 / GRAPH_DIRECTIONS as f64).collect();
    let mut fan = SectorRows::new(1);
    let (fixed, free) = slot_patch();
    fan.add_patch(&theta, 1., 1., 1e-12, fixed, free)?;
    for (name, y, rounded) in [("satisfied", 5., true), ("near-raw", 4., false), ("near-rounded", 4., true)] {
        emit_scan(name, &fan, &[y], rounded)?;
    }
    let mut underflow = SectorRows::new(2);
    underflow.add_patch(&[0., 0.], 1., 1., 0., vec![scalar(-0.5), scalar(0.), scalar(0.)],
        vec![scalar(1e-100), scalar(1e300), scalar(0.), scalar(0.), scalar(0.), scalar(0.)])?;
    emit_scan("underflow", &underflow, &[1e100, 0.], false)?;
    Ok(())
}

fn emit_scan(name: &str, rows: &SectorRows, y: &[f64], rounded: bool) -> Result<(), Box<dyn Error>> {
    let before = rows.rows_built();
    let violations = rows.violated(y, 0., &vec![false; rows.slot_count()], rounded)?;
    let mut values = vec![rows.slot_count() as f64, (rows.rows_built() - before) as f64];
    for (slack, slot) in violations {
        values.extend([slot as f64, slack]);
    }
    emit(name, &values);
    Ok(())
}

fn bump() -> Result<(), Box<dyn Error>> {
    let patches = [bump_patch(false), bump_patch(false)];
    let curvatures = patch_curvatures(&patches, Vec3::Z, 6)?.map_err(|_| "the bump projection folds")?;
    let basis = [vec![0.3], vec![-2.125]];
    let dense = sector_conditions(&patches, &curvatures, &[0., 0.123], &[0.25], &basis, 2)?;
    let streamed = sector_rows(&patches, &curvatures, &[0., 0.123], &[0.25], &basis, 2)?;
    let mut values = vec![streamed.slot_count() as f64, dense.b.len() as f64];
    for row in (0..dense.b.len()).step_by(251) {
        values.extend([dense.c[2 * row], dense.c[2 * row + 1], dense.b[row]]);
    }
    emit("dense-fan", &values);

    for (name, rounded) in [("solve-raw", false), ("solve-rounded", true)] {
        let rows = sector_rows(&patches[..1], &curvatures[..1], &[-1.], &[0.], &[vec![1.]], 1)?;
        let mut stats = QpStats::default();
        let QpOutcome::Solved(solution) = dual_qp_source(&[1.], &[2.], &rows, 1, 1e-13, rounded, &mut stats)?
            else { return Err("the strictly convex bump program should solve".into()) };
        let net = affine_net(&patches[0], &solution, Vec3::Z)?;
        let accepted = certified_convex(&[net], &[], Vec3::Z, 6)?.is_ok();
        emit(name, &[solution[0], u8::from(accepted) as f64, stats.rows_built as f64,
            stats.peak_rows_held as f64, stats.steps as f64]);
    }
    let folds = [bump_patch(false), bump_patch(true)];
    let fold = patch_curvatures(&folds, Vec3::Z, 6)?.err().ok_or("expected the second projection to fold")?;
    emit("fold", &[fold as f64]);
    Ok(())
}

fn constant(p: usize, q: usize, value: f64) -> Tensor {
    Tensor { p, q, c: vec![value; (p + 1) * (q + 1)] }
}

fn scalar(value: f64) -> Vec<Tensor> {
    vec![constant(0, 0, value)]
}

fn slot_patch() -> (Vec<Vec<Tensor>>, Vec<Vec<Tensor>>) {
    let mut fixed = vec![Vec::new(); 3];
    let mut free = vec![Vec::new(); 3];
    for component in 0..3 {
        for piece in 0..2 {
            let mut base = constant(0, 1, 0.);
            let mut share = constant(0, 1, 0.);
            if component != 1 {
                for i in 0..2 {
                    base.c[i] = -((1 + 2 * piece + i) as f64);
                    share.c[i] = 1.;
                }
            }
            fixed[component].push(base);
            free[component].push(share);
        }
    }
    (fixed, free)
}

fn bump_patch(folded: bool) -> AffinePatch {
    let mut pts = Vec::new();
    let mut z = Vec::new();
    for i in 0..=2 {
        for j in 0..=2 {
            let x = if folded { if i == 1 { -1. } else { 1. } } else { f64::from(i) / 2. };
            pts.push([x, f64::from(j) / 2., 0., 1.]);
            z.push(f64::from(u8::from(i == 2) + u8::from(j == 2)));
        }
    }
    AffinePatch { base: Net { p: 2, q: 2, pts }, index: vec![0], z: vec![Tensor { p: 2, q: 2, c: z }] }
}

fn emit(name: &str, values: &[f64]) {
    print!("{name}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}
