use solidcore_record::brep::{Brep, Curve, Edge, Region, Shell, Vertex, VERSION};
use solidcore_tess::{MeshTolerance, curve_points, plan};

pub(super) fn run() {
    super::row("mesh-tolerance-presets", [0., 3., 10., 20000., -1., f64::NAN].into_iter().flat_map(|size| {
        let view = MeshTolerance::display_of(size);
        let export = MeshTolerance::export_of(size);
        [view.chord, view.angle.unwrap(), export.chord, export.angle.unwrap_or(0.)]
    }));
    let request = MeshTolerance { chord: -0., angle: Some(f64::from_bits(0x7ff8_0000_0000_0001)) };
    super::row("mesh-tolerance-keys", [f64::from(MeshTolerance::chord(-0.).key() != MeshTolerance::chord(0.).key()),
        f64::from(request.key() != MeshTolerance::chord(-0.).key()),
        f64::from(request.key() != MeshTolerance { angle: Some(f64::from_bits(0x7ff8_0000_0000_0002)), ..request }.key())]);

    let a = [10., 0., 0.];
    let b = [0., 10., 0.];
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let arc = Curve::RationalSpline { knots: vec![0., 0., 0., 1., 1., 1.],
        homogeneous: vec![[10., 0., 0., 1.], [10. * w, 10. * w, 0., w], [0., 10., 0., 1.]] };
    let record = Brep { version: VERSION, tolerance: 1e-7, regions: vec![Region { shells: vec![0], void: false }],
        vertices: [a, b].map(|point| Vertex { point, tolerance: 1e-7 }).to_vec(),
        edges: vec![Edge { curve: arc.clone(), nurbs: None, interval: [0., 1.], vertices: [0, 1], tolerance: 1e-7, uses: vec![] }],
        shells: vec![Shell::Wire { edges: vec![0] }], faces: vec![] };
    let nodes = plan(&record, &MeshTolerance::chord(1e-10), 20000.).unwrap().0.edges.remove(0);
    super::row("mesh-tolerance-size-floor", nodes.into_iter().flat_map(|p| [p.x, p.y, p.z]));
    for (label, tolerance) in [
        ("invalid", MeshTolerance { chord: f64::NAN, angle: Some(f64::INFINITY) }),
        ("angle-floor", MeshTolerance { chord: 1., angle: Some(1e-12) }),
    ] {
        super::row(&format!("mesh-tolerance-{label}"), curve_points(&arc, [0., 1.], tolerance).unwrap().into_iter().flatten());
    }
}
