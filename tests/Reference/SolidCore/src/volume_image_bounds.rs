use solidcore::{Kernel, Vec3};
use solidcore::geom::{extent3d::Extent3d, pseudo_box::PseudoBox};
use solidcore::surface::{
    bend_volume::BendVolume, twist_volume::TwistVolume, unbend_volume::UnbendVolume,
    volume::EvalOptions,
};

pub(super) fn run() {
    let k = Kernel::default();
    let twist = TwistVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 6., 1e-4);
    let left = TwistVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, -6., 1e-4);
    let bend = BendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4);
    let unbend = UnbendVolume::create(Vec3::ZERO, Vec3::Z, Vec3::X, 2.5, 1e-4);
    for (label, volume, parameters) in [
        ("twist-short", &twist, box_of([1., -1., -0.4, 3., 1.7, 1.9])),
        ("twist-negative", &left, box_of([1., -1., -0.4, 3., 1.7, 1.9])),
        ("twist-full", &twist, box_of([1., -1., -2., 3., 1.7, 7.])),
        ("bend-short", &bend, box_of([1.2, 1.25, -1., 3., 4.75, 2.])),
        ("bend-wide", &bend, box_of([1.2, -5.5, -1., 3., 6.25, 2.])),
        ("bend-outside", &bend, box_of([1.2, 6.25, -1., 3., 9.25, 2.])),
        ("bend-radial-ray", &bend, box_of([1.2, -3., -1., 1234567., -0.5, 2.])),
        ("unbend-regular", &unbend, box_of([1.25, 0.4, -1., 3., 1.7, 2.])),
        ("unbend-cut", &unbend, box_of([-3., -1., -1., -1.25, 1.7, 2.])),
        ("unbend-origin", &unbend, box_of([-2., -1.2, -1., 3., 1.7, 2.])),
    ] {
        let mut bounds = Extent3d::new();
        let mut oriented = PseudoBox::new();
        let ok = volume.evaluate_bounding_box_simple(&k, &parameters, None, Some(&mut bounds), Some(&mut oriented)).is_ok();
        super::row(&format!("volume-box-{label}"), [f64::from(ok)].into_iter().chain(read(&bounds, &oriented)));
    }

    let tilted = TwistVolume::create(Vec3::new(3., -2., 1.5), Vec3::new(0., 0.6, 0.8), Vec3::X, 6., 1e-4);
    let parameters = box_of([1., -1., -0.4, 3., 1.7, 1.9]);
    let mut bounds = Extent3d::new();
    let mut oriented = PseudoBox::new();
    let ok = tilted.evaluate_bounding_box(&k, &parameters, None, Some(&mut bounds), Some(&mut oriented), None, None, false).is_ok();
    super::row("volume-box-twist-world", [f64::from(ok)].into_iter().chain(read(&bounds, &oriented)));

    let mut chain = tilted;
    chain.add_next_map(bend, 2).unwrap();
    let parameters = box_of([1., 0.1, 0.3, 2.5, 0.8, 0.7]);
    let opts = EvalOptions::default();
    let samples = (0..=4).flat_map(|i| (0..=4).flat_map(move |j| (0..=4).map(move |l| (i, j, l))));
    super::row("volume-box-chain-nodes", samples.flat_map(|(i, j, l)| {
        let point = parameters.evaluate(f64::from(i) / 4., f64::from(j) / 4., f64::from(l) / 4.);
        coords(chain.evaluate(point, 0, &opts).unwrap()[0])
    }));

    let trim = BendVolume::from_members(2.5, 1e-4);
    for (label, input) in [
        ("inside", [0.0, -1., -2., 2., 4., 3.]), ("shifted", [1., 15.5, -2., 2., 17., 3.]),
        ("lower-shifted", [1., -17., -2., 2., -15.5, 3.]),
        ("seam", [1., 7.82, -2., 2., 8., 3.]), ("whole", [1., -20., -2., 2., 15., 3.]),
        ("null-radius", [-2., -1., -2., 0., 4., 3.]),
    ] {
        let mut bounds = Extent3d::new();
        let ok = trim.trim_param_bounding_box_simple(&box_of(input), &mut bounds).is_ok();
        super::row(&format!("bend-trim-{label}"), [f64::from(ok)].into_iter()
            .chain([bounds.min(), bounds.max()].into_iter().flat_map(coords)));
    }
}

fn box_of([x0, y0, z0, x1, y1, z1]: [f64; 6]) -> Extent3d {
    Extent3d::from_bounds(x0, y0, z0, x1, y1, z1)
}

fn coords(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

fn read(bounds: &Extent3d, oriented: &PseudoBox) -> Vec<f64> {
    [bounds.min(), bounds.max()].into_iter().flat_map(coords)
        .chain(oriented.basis().iter().copied().flat_map(coords))
        .chain(oriented.intervals().iter().flat_map(|axis| [axis.min(), axis.max()])).collect()
}
