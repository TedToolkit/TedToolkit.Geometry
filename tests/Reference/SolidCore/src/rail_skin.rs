use solidcore_ops::{Body, Error, sweep::{Curve, birail::sweep_two_rails, railed::{RailFit, RailLoft, RailSection, loft_rails}}};
use std::error::Error as StdError;

type Result<T> = std::result::Result<T, Box<dyn StdError>>;
const BUMP: [[f64; 3]; 4] = [[0., 0., 0.], [2., 0., 3.], [8., 0., 3.], [10., 0., 0.]];

pub(super) fn run() -> Result<()> {
    let a = line([0.; 3], [0., 20., 0.]);
    let b = line([10., 0., 0.], [10., 20., 0.]);
    let profile = [line([0.; 3], [10., 0., 0.])];
    let (strip, bound) = sweep_two_rails(&profile, [&a, &b], RailFit::Scale, 1e-6)?;
    print_row("birail-strip", &[strip.area(1e-7)?, bound, edge_gap(&strip, [5., 20., 0.])?]);

    let raised = [cubic(BUMP)];
    let diverging = line([10., 0., 0.], [20., 20., 0.]);
    for (key, mode, z) in [("birail-scale", RailFit::Scale, 4.5), ("birail-stretch", RailFit::Stretch, 2.25)] {
        let (sheet, bound) = sweep_two_rails(&raised, [&diverging, &a], mode, 1e-6)?;
        print_row(key, &[bound, edge_gap(&sheet, [10., 20., z])?, edge_gap(&sheet, [5., 0., 2.25])?]);
    }
    let curved_a = cubic([[0., 0., 0.], [0., 7., 1.], [-1., 14., -1.], [0., 20., 0.]]);
    let curved_b = cubic([[10., 0., 0.], [12., 7., 0.], [13., 14., 1.], [12., 20., 0.]]);
    let (curved, bound) = sweep_two_rails(&raised, [&curved_a, &curved_b], RailFit::Scale, 1e-3)?;
    print_row("birail-curved", &[bound, edge_gap(&curved, [0., 20., 0.])?, edge_gap(&curved, [12., 20., 0.])?]);

    let circle = |x| rational(2, vec![
        [x, 0., 0., 1.], [x, 10., 0., std::f64::consts::FRAC_1_SQRT_2], [x, 10., 10., 1.],
    ]);
    let rational_profile = [rational(3, vec![
        [0., 0., 0., 1.], [2., 0., 3., 0.85], [8., 0., 3., 1.2], [10., 0., 0., 1.],
    ])];
    let (rational_sheet, bound) = sweep_two_rails(&rational_profile, [&circle(0.), &circle(10.)], RailFit::Scale, 1e-3)?;
    print_row("birail-rational", &[bound, edge_gap(&rational_sheet, [0., 10., 10.])?,
        edge_gap(&rational_sheet, [10., 10., 10.])?]);

    let spatial = [cubic([[0., 0., 0.], [2., 1., 1.], [8., -0.7, 3.], [10., 0., 0.]])];
    let (spatial_sheet, bound) = sweep_two_rails(&spatial, [&a, &b], RailFit::Scale, 1e-6)?;
    print_row("birail-spatial", &[bound, edge_gap(&spatial_sheet, [5., 20.1125, 1.5])?,
        spatial_sheet.area(1e-7)?]);
    let closed = [profile[0].clone(), line([10., 0., 0.], [0.; 3])];
    print_row("birail-closed", &[f64::from(u8::from(sweep_two_rails(&closed, [&a, &b], RailFit::Scale, 1e-6).is_err()))]);

    for (key, sections, rails) in [
        ("rail-frustum", vec![square(1., 0.), square(2., 10.)], vec![line([1., -1., 0.], [2., -2., 10.])]),
        ("rail-two-guides", vec![square(1., 0.), square(1.5, 5.), square(2., 10.)],
            vec![line([1., -1., 0.], [2., -2., 10.]), line([-1., 1., 0.], [-2., 2., 10.])]),
    ] {
        let body = loft_rails(&sections, &rails, &RailLoft::new(1e-6))?;
        let (record, _) = body.to_record()?;
        print_row(key, &[body.volume(1e-9)?, body.area(1e-8)?, record.faces.len() as f64]);
    }
    let annulus = |z| {
        let mut profile = square(2., z);
        let hole = [[1., -1., z], [-1., -1., z], [-1., 1., z], [1., 1., z]];
        profile.curves.extend((0..4).map(|i| line(hole[i], hole[(i + 1) % 4])));
        profile
    };
    let hollow = loft_rails(&[annulus(0.), annulus(8.)], &[line([2., -2., 0.], [2., -2., 8.])], &RailLoft::new(1e-6))?;
    let (hollow_record, _) = hollow.to_record()?;
    print_row("rail-hollow", &[hollow.volume(1e-9)?, hollow.area(1e-8)?, hollow_record.faces.len() as f64]);

    let diagonal_section = |y| RailSection { origin: [0., y, 0.], normal: [0., 1., 0.],
        curves: vec![Curve::Nurbs { degree: 1, points: vec![[0., y, 0., 1.], [2.5, y, 0., 1.], [10., y, 0., 1.]],
            knots: vec![0., 0., 0.25, 1., 1.] }] };
    let diagonal_rail = Curve::Nurbs { degree: 1, points: vec![[4., 0., 0., 1.], [2.11, 6.3, 0., 1.], [1., 10., 0., 1.]],
        knots: vec![0., 0., 0.63, 1., 1.] };
    let diagonal = loft_rails(&[diagonal_section(0.), diagonal_section(4.), diagonal_section(10.)], &[diagonal_rail],
        &RailLoft { cap: false, ..RailLoft::new(1e-7) })?;
    print_row("rail-diagonal", &[diagonal.area(1e-9)?, edge_gap(&diagonal, [5., 10., 0.])?]);

    let winding = cubic([[1., -1., 0.], [4., -4., 3.], [0., 0., 7.], [2., -2., 10.]]);
    let how = RailLoft { max_wires: 3, ..RailLoft::new(1e-9) };
    match loft_rails(&[square(1., 0.), square(2., 10.)], &[winding], &how) {
        Err(Error::RailPastTolerance { asked, reached, wires }) => print_row("rail-wire-limit", &[asked, reached, wires as f64]),
        _ => return Err("expected a native wire budget refusal".into()),
    }
    Ok(())
}

fn line(start: [f64; 3], end: [f64; 3]) -> Curve { Curve::Line { start, end } }

fn cubic(controls: [[f64; 3]; 4]) -> Curve {
    Curve::Nurbs {
        degree: 3,
        points: controls.into_iter().map(|[x, y, z]| [x, y, z, 1.]).collect(),
        knots: vec![0., 0., 0., 0., 1., 1., 1., 1.],
    }
}

fn rational(degree: usize, points: Vec<[f64; 4]>) -> Curve {
    let knots = std::iter::repeat_n(0., degree + 1).chain(std::iter::repeat_n(1., degree + 1)).collect();
    Curve::Nurbs { degree, points, knots }
}

fn square(s: f64, z: f64) -> RailSection {
    let corners = [[s, -s, z], [s, s, z], [-s, s, z], [-s, -s, z]];
    RailSection { origin: [0., 0., z], normal: [0., 0., 1.],
        curves: (0..4).map(|i| line(corners[i], corners[(i + 1) % 4])).collect() }
}

fn edge_gap(body: &Body, position: [f64; 3]) -> Result<f64> {
    let (_, order) = body.to_record()?;
    Ok((0..order.edges.len())
        .filter_map(|i| body.edge_closest_point(&order, i, position).ok().flatten().map(|sample| sample.distance))
        .min_by(f64::total_cmp).ok_or("no native edges for a witness point")?)
}

fn print_row(key: &str, values: &[f64]) {
    print!("{key}");
    for value in values { print!("\t{value:.17e}"); }
    println!();
}
