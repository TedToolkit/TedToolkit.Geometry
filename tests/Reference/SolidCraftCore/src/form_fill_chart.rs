// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

use solidcore::eval::plan::{EvalSurface, uv};
use solidcore::Vec3 as KernelVec;
use solidcore_ops::form_fill::rechart::{FitError, Source, Tensor, append_guides, atlas_domains, point,
    quarters, rectangle, restricted, singular_corner, trim};
use solidcore_record::Vec3;

const CHART: [[f64; 2]; 2] = [[2., 6.], [-1., 3.]];
const UNIT: [[f64; 2]; 2] = [[0., 1.], [0., 1.]];
const LARGE: [[f64; 2]; 2] = [[0., 2.], [0., 2.]];
const NOTCH: [[f64; 2]; 6] = [[0., 0.], [2., 0.], [2., 1.], [1., 1.], [1., 2.], [0., 2.]];

fn row(key: &str, values: impl IntoIterator<Item = f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value:.17e}");
    }
    println!();
}

fn xyz(p: Vec3) -> [f64; 3] { [p.x, p.y, p.z] }

fn main() {
    exact_chart();
    sample_fit();
}

fn cylinder() -> Tensor {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    Tensor {
        degree: [2, 1],
        knots: [vec![2., 2., 2., 6., 6., 6.], vec![-1., -1., 3., 3.]],
        controls: [0., 2.].into_iter().flat_map(|z| [[1., 0., z, 1.], [w, w, z * w, w], [0., 1., z, 1.]]).collect(),
    }
}

fn plane(domain: [[f64; 2]; 2], z: f64) -> Tensor {
    let [[u0, u1], [v0, v1]] = domain;
    Tensor { degree: [1, 1], knots: [vec![u0, u0, u1, u1], vec![v0, v0, v1, v1]],
        controls: [v0, v1].into_iter().flat_map(|y| [u0, u1].map(|x| [x, y, z, 1.])).collect() }
}

fn exact_chart() {
    row("quarters", quarters(CHART).unwrap().into_iter().flatten().flatten());
    row("rectangle", rectangle(CHART).into_iter().flatten());
    row("trim-classes", [f64::from(trim(&rectangle(CHART)).unwrap().rectangular), f64::from(trim(&NOTCH).unwrap().rectangular)]);
    let knots = [vec![0., 0., 0.5, 0.5, 1., 1.], vec![0., 0., 0.25, 0.75, 1., 1.]];
    row("cells", atlas_domains(&knots, [[0.1, 0.9], [0.15, 0.8]]).unwrap().into_iter().flatten().flatten());
    let original = cylinder();
    let crop = restricted(&original, [[3., 5.], [0., 2.]]).unwrap();
    row("restricted-knots", crop.knots.iter().flatten().copied());
    row("restricted-controls", crop.controls.iter().flatten().copied());
    let before = Source::new(original).unwrap();
    let after = Source::new(crop).unwrap();
    let samples = [[3., 0.], [3.5, 0.5], [4.8, 1.7], [5., 2.]];
    row("restricted-corners", samples.into_iter().flat_map(|uv| xyz(after.point(uv).unwrap())));
    let [leave, normal] = before.frame([4., 1.], Vec3::new(0., 0., 2.)).unwrap();
    row("cylinder-frame", xyz(leave).into_iter().chain(xyz(normal)));

    let original = cylinder();
    let eval = EvalSurface::nurbs(original.degree, original.knots, [3, 2], original.controls);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let target = Vec3::new(1.02 * w, 1.02 * w, 1.);
    let at = uv::project_with(&eval, &uv::domain(&eval), &uv::Starts::default(), target, None, f64::INFINITY).unwrap();
    let witness = eval.derivs(at[0], at[1]).unwrap().0;
    let distance = KernelVec::from_array(xyz(target)).distance(KernelVec::from_array(xyz(witness)));
    row("cylinder-project", at.into_iter().chain(xyz(witness)).chain([distance]));

    let tiny = plane([[0., 1e-15], [0., 1.]], 0.);
    let controls = plane(UNIT, 0.).controls;
    let positions = [[0.25e-15, 0.1], [f64::from_bits(1e-15f64.to_bits() + 1), f64::from_bits(1f64.to_bits() + 1)]];
    row("tiny-points", positions.into_iter().flat_map(|uv| xyz(point(tiny.degree, &tiny.knots, [2, 2], &controls, uv, |h| *h).unwrap())));
    let round = Tensor { degree: [1, 2], knots: [vec![0., 0., 1., 1.], vec![0., 0., 0., 1., 1., 1.]],
        controls: (0..3).flat_map(|j| (0..2).map(move |i| {
            let (u, v) = (f64::from(i), f64::from(j) / 2.);
            [u + v, u * v + if j == 2 { 1. } else { 0. }, u * v, 1.]
        })).collect() };
    row("singular-corner", [singular_corner(&round).unwrap().unwrap() as f64, f64::from(singular_corner(&plane(UNIT, 2.)).unwrap().is_none())]);

    let many = (0..=17).map(|i| f64::from(i) / 17.).collect::<Vec<_>>();
    row("chart-refusals", [
        atlas_domains(&[many.clone(), many], UNIT).is_err(),
        trim(&[[0., 0.], [1., 0.], [f64::INFINITY, 1.]]).is_err(),
        restricted(&cylinder(), [[1., 5.], [0., 2.]]).is_err(),
        quarters([[1., f64::from_bits(1f64.to_bits() + 1)], [0., 1.]]).is_err(),
        before.frame([2. - 2. * f64::EPSILON, 1.], Vec3::new(0., 0., 1.)).is_none(),
    ].map(f64::from));
}

fn sample_fit() {
    let source = Source::new(plane(UNIT, 2.)).unwrap();
    let wire = rectangle(UNIT);
    let guides = source.guides(&wire, UNIT).unwrap();
    row("guides", guides.iter().copied().flat_map(xyz));
    let target = Vec3::new(0.123, 0.321, 2.);
    let other = Vec3::new(0.682, 0.261, 2.);
    let misses = [(1., guides[0]), (0.5, target), (0.4, target), (0.3, other)];
    let updated = append_guides(&guides, &misses, 0.05, 50).unwrap();
    row("updated-guides", [updated.len() as f64].into_iter().chain(xyz(*updated.last().unwrap())));

    let fit = Source::new(plane(UNIT, 2.001)).unwrap();
    let (distance, misses) = source.measure(&wire, UNIT, &[fit]).unwrap();
    row("measured-plane", [distance, misses.len() as f64, f64::from(misses.windows(2).all(|p| p[0].0 >= p[1].0))]);

    let concave = Source::new(plane(LARGE, 2.)).unwrap();
    let patches = [Source::new(plane([[0., 1.], [0., 2.]], 2.002)).unwrap(),
        Source::new(plane([[1., 2.], [0., 1.]], 2.002)).unwrap()];
    let (distance, misses) = concave.measure(&NOTCH, LARGE, &patches).unwrap();
    row("concave-measure", [distance, misses.len() as f64]);
    row("concave-guides", concave.guides(&NOTCH, LARGE).unwrap().into_iter().flat_map(xyz));
    row("fit-refusals", [
        concave.measure(&NOTCH, LARGE, &[Source::new(plane(LARGE, 2.002)).unwrap()]).is_err(),
        append_guides(&guides, &[], 0.05, 65).is_err(),
        append_guides(&guides, &[(f64::NAN, target)], 0.05, 64).is_err(),
    ].map(f64::from));

    let mut rounds = Vec::new();
    let result = source.fit(&wire, 0.0005, 64, |guides| {
        rounds.push(guides.len() as f64);
        let z = if rounds.len() == 1 { 2.001 } else { 2.0001 };
        Ok::<_, ()>((rounds.len(), vec![Source::new(plane(UNIT, z)).unwrap()]))
    });
    let Ok((candidate, distance)) = result else { panic!("guide retry must converge") };
    row("fit-retry", [candidate as f64, distance].into_iter().chain(rounds));

    let mut attempts = 0;
    let result = source.fit(&wire, 0.0005, guides.len(), |_| {
        attempts += 1;
        Ok::<_, ()>(((), vec![Source::new(plane(UNIT, 2.001)).unwrap()]))
    });
    let Err(FitError::Distance(distance)) = result else { panic!("guide limit must leave a measured miss") };
    row("fit-cap", [attempts as f64, distance]);
}
