// Observations from the pinned private solver.
use super::qp::{QpOutcome, QpRows, QpStats, dual_qp_rows_with_stats, dual_qp_source};
use solidcore::Result;
use std::cell::{Cell, RefCell};
use std::error::Error;

pub(crate) fn run() -> std::result::Result<(), Box<dyn Error>> {
    let h = &[1., 0., 0., 0., 1., 0., 0., 0., 1.];
    let identity = &[1., 0., 0., 1.];
    let next = f64::from_bits(1.0f64.to_bits() + 1);
    for (mode, rounding) in [("raw", false), ("rounded", true)] {
        for (name, hessian, linear, coefficients, bounds, tol) in [
            ("coupled", &[4., 1., 1., 2.][..], &[-3., 1.][..], &[][..], &[][..], 1e-13),
            ("drop", &h[..], &[0.; 3][..], &[4., 4., 0., 0., 0., 3., 1., 0., 0.][..], &[4., 3., 2.][..], 1e-13),
            ("contradiction", &[1.][..], &[0.][..], &[1., -1.][..], &[1., 0.][..], 1e-13),
            ("undetermined", &[1.][..], &[0.][..], &[1., -1.][..], &[1., -1. + 1e-12][..], 1e-13),
            ("semidefinite", &[1.; 4][..], &[0.; 2][..], &[][..], &[][..], 1e-13),
            ("dot-bound", &[1.][..], &[-1.][..], &[1.][..], &[next][..], 0.),
            ("ties", &[1.][..], &[0.][..], &[1.; 4][..], &[1.; 4][..], 1e-13),
            ("empty-order", &[][..], &[][..], &[][..], &[1.][..], 1e-13),
        ] {
            let mut stats = QpStats::default();
            let result = dual_qp_rows_with_stats(hessian, linear, coefficients, bounds,
                linear.len(), bounds.len(), tol, rounding, &mut stats)?;
            emit(&format!("{name}-{mode}"), result.clone(), stats);

            // Port of generated_rows_preserve_skips_ties_and_selection and the
            // native differential between stored and generated constraints.
            let source = Sparse { coefficients, bounds, order: linear.len() };
            let mut stats = QpStats::default();
            let generated = dual_qp_source(hessian, linear, &source, linear.len(), tol, rounding, &mut stats)?;
            if generated != result {
                return Err(format!("{name}-{mode} generated different results").into());
            }
            emit(&format!("{name}-sparse-{mode}"), generated, stats);
        }

        let source = Traced { rows: BlockRows(Cell::new(0)), selected: RefCell::new(Vec::new()) };
        let mut stats = QpStats::default();
        let result = dual_qp_source(identity, &[0.; 2], &source, 2, 1e-13, rounding, &mut stats)?;
        emit(&format!("blocks-{mode}"), result, stats);
        let scans = source.selected.into_inner();
        let [first, second, third] = scans.as_slice() else { return Err("expected three native scans".into()) };
        let expected_first: Vec<_> = (0..4000).step_by(2).collect();
        let expected_second: Vec<_> = (4002..8002).step_by(2).collect();
        if !first.is_empty() || second != &expected_first || third.len() != 4000 ||
            third[..2000] != expected_first || third[2000..] != expected_second {
            return Err("native blocks selected the wrong stable slots".into());
        }
    }
    Ok(())
}

fn emit(name: &str, result: QpOutcome, stats: QpStats) {
    let code = match &result {
        QpOutcome::Solved(_) => 0,
        QpOutcome::Infeasible { proven: true } => 1,
        QpOutcome::Infeasible { proven: false } => 2,
        QpOutcome::NotDefinite => 3,
    };
    print!("{name}\t{code}\t{}\t{}\t{}", stats.rows_built, stats.peak_rows_held, stats.steps);
    if let QpOutcome::Solved(values) = result {
        for value in values {
            print!("\t{value:.17e}");
        }
    }
    println!();
}

struct Sparse<'a> {
    coefficients: &'a [f64],
    bounds: &'a [f64],
    order: usize,
}

impl QpRows for Sparse<'_> {
    fn slot_count(&self) -> usize {
        self.bounds.len() * 2
    }

    fn row(&self, slot: usize, scratch: &mut Vec<f64>) -> Result<Option<f64>> {
        if slot % 2 != 0 {
            return Ok(None);
        }
        let row = slot / 2;
        scratch.clear();
        scratch.extend_from_slice(&self.coefficients[row * self.order..(row + 1) * self.order]);
        Ok(Some(self.bounds[row]))
    }
}

struct BlockRows(Cell<usize>);

impl QpRows for BlockRows {
    fn slot_count(&self) -> usize {
        8002
    }

    fn rows_built(&self) -> usize {
        self.0.get()
    }

    fn row(&self, slot: usize, scratch: &mut Vec<f64>) -> Result<Option<f64>> {
        self.0.set(self.0.get() + 1);
        if slot % 2 != 0 {
            return Ok(None);
        }
        let (row, bound) = if slot < 4002 { ([1., 0.], 1.) } else { ([-1., 1.], 0.) };
        scratch.clear();
        scratch.extend_from_slice(&row);
        Ok(Some(bound))
    }
}

struct Traced<R> {
    rows: R,
    selected: RefCell<Vec<Vec<usize>>>,
}

impl<R: QpRows> QpRows for Traced<R> {
    fn slot_count(&self) -> usize {
        self.rows.slot_count()
    }

    fn rows_built(&self) -> usize {
        self.rows.rows_built()
    }

    fn row(&self, slot: usize, scratch: &mut Vec<f64>) -> Result<Option<f64>> {
        self.rows.row(slot, scratch)
    }

    fn violated(&self, y: &[f64], tol: f64, taken: &[bool], rounding: bool) -> Result<Vec<(f64, usize)>> {
        self.selected.borrow_mut().push(taken.iter().enumerate().filter_map(|(slot, &selected)|
            selected.then_some(slot)).collect());
        self.rows.violated(y, tol, taken, rounding)
    }
}
