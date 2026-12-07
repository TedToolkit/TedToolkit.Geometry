use solidcore::{Transform, geom::certified::Verdict};
use solidcore_ops::affine as a;

pub(super) fn run() {
    let turn = a::rotation([1., 2., 3.], [1., -2., 2.], 0.7).unwrap();
    let shift = a::translation([4., -5., 6.]).unwrap();
    let scale = a::scaling([-1., 0.5, 2.], 2.5).unwrap();
    let mirror = a::reflection([7., 5., -1.], [0., 3., 0.]).unwrap();
    let composed = a::then(&a::then(&turn, &shift).unwrap(), &scale).unwrap();
    let inverse = a::inverse(&composed).unwrap();
    super::row("affine-operations-maps", [turn, shift, scale, mirror, composed, inverse].into_iter().flatten().flatten());
    let original = [[1., 2., 3.], [4., 5., 6.], [-2., -3., -4.]];
    super::row("affine-operations-points", original.into_iter().flat_map(|p| a::apply_point(&composed, p)));
    super::row("affine-operations-pivot", a::pivot_displacement(&composed, [4., -2., 3.]).unwrap());

    let origin = [11., -4., 2.];
    let direction = [-2., 3., -0.5];
    let range = a::span_along([-2., 1., 3.], [4., 5., 9.], origin, direction).unwrap();
    let (lo, hi) = a::moved_box(&composed, [-2., 1., 3.], [4., 5., 9.]).unwrap();
    let tiny = [2_f64.powi(-53), 0., 0.];
    let (tiny_lo, tiny_hi) = a::moved_box(&a::translation([1., 0., 0.]).unwrap(), tiny, tiny).unwrap();
    let (empty_lo, empty_hi) = a::moved_box(&composed, [1., 0., 0.], [0., 1., 1.]).unwrap();
    super::row("affine-operations-bounds", range.into_iter().chain([a::distance_along(origin, direction, [2., 3., 4.])])
        .chain(lo).chain(hi).chain(tiny_lo).chain(tiny_hi).chain(empty_lo).chain(empty_hi));

    let fallback = a::orthonormal_axes([0., 4., 0.], [0., 0., 0.]).unwrap();
    let oriented = a::orthonormal_axes([2., 1., 3.], [-1., -4., 5.]).unwrap();
    let turn = a::rotation([0.; 3], [0., 0., 1.], std::f64::consts::FRAC_PI_2).unwrap();
    let skew = a::rigid_plane_axes(&turn, [2., 0., 0.], [1., 3., 0.]).unwrap();
    let remote = a::then(&turn, &a::translation([1e16, 1e16, 0.]).unwrap()).unwrap();
    let (remote_origin, remote_axes) = a::rigid_plane_through(&remote, [2., 1., 3.], [2.25, 1., 3.], [2., 1.5, 3.]).unwrap();
    let tilt = a::rotation([0.; 3], [1., 0., 0.], 1.5e-6).unwrap();
    let increment = a::rotation([0.; 3], [0., 0., 1.], 1_f64.to_radians()).unwrap();
    let [mut u, mut v] = a::rigid_plane_axes(&tilt, [2., 0., 0.], [0., 3., 0.]).unwrap();
    for _ in 0..360 {
        [u, v] = a::rigid_plane_axes(&increment, u, v).unwrap();
    }
    super::row("affine-operations-planes", fallback.into_iter().flatten().chain(oriented.into_iter().flatten())
        .chain(skew.into_iter().flatten()).chain(remote_origin).chain(remote_axes.into_iter().flatten()).chain(u).chain(v));

    let diagonal = |x, y, z| [[x,0.,0.,0.],[0.,y,0.,0.],[0.,0.,z,0.],[0.,0.,0.,1.]];
    let mut non_affine = diagonal(1., 1., 1.);
    non_affine[1][3] = 0.01;
    let dependent = [[1.,1.,0.,0.],[1.,1.,0.,0.],[0.,0.,1.,0.],[0.,0.,0.,1.]];
    let verdict = |m, ratio| match (Transform { m }).is_regular(ratio) {
        Verdict::Yes => 1., Verdict::No => -1., Verdict::Undecided => 0.,
    };
    super::row("affine-operations-regularity", [
        verdict(composed, 1e-9), verdict(diagonal(1., 1., 1e-10), 1e-9),
        verdict(diagonal(1., 1., 0.), 0.), verdict(dependent, 0.),
        verdict(diagonal(1e-300, 1e-300, 1e-300), 1e-9), verdict(diagonal(1e300, 1e300, 1e300), 1e-9),
        verdict(non_affine, 0.), verdict(diagonal(1., 1., 1.), f64::NAN),
        f64::from(a::inverse(&diagonal(1., 1., 1e-10)).is_err()),
        f64::from(a::inverse(&non_affine).is_err()),
    ]);

    let rect = a::picture_frame([2., 3.], [6., 3.], None, 0.5).unwrap();
    let angled = a::picture_frame([2., 3.], [6., 3.], Some([1., 5.]), 0.5).unwrap();
    let negative = a::picture_frame([2., 3.], [6., 3.], None, -0.5).unwrap();
    let on_z = |quad: [[f64; 2]; 4]| quad.map(|p| [p[0], p[1], 2.]);
    let corners = on_z(angled);
    let (normal, front, back) = a::lifted_quad(corners, 0.25).unwrap();
    let (rect_width, rect_stretched) = a::picture_fit(on_z(rect)[0], on_z(rect)[1], on_z(rect)[3], 0.5).unwrap();
    let (width, stretched) = a::picture_fit(corners[0], corners[1], corners[3], 0.5).unwrap();
    let p = a::parallelogram_point(corners[0], [4.,0.,0.], [-1.,2.,0.], 0.25, 0.75);
    super::row("affine-operations-quads", rect.into_iter().flatten().chain(angled.into_iter().flatten()).chain(negative.into_iter().flatten())
        .chain([rect_width, f64::from(rect_stretched), width, f64::from(stretched)])
        .chain(normal).chain(front.into_iter().flatten()).chain(back.into_iter().flatten()).chain(p));

    super::row("affine-operations-invalid", [
        a::translation([f64::NAN, 0., 0.]).is_err(),
        a::rotation([0.;3], [0.;3], 1.).is_err(),
        a::scaling([0.;3], 0.).is_err(),
        a::reflection([0.;3], [0.;3]).is_err(),
        a::span_along([0.;3], [2.;3], [0.;3], [f64::MAX, 1., 1.]).is_err(),
        a::moved_box(&a::translation([1.;3]).unwrap(), [0.;3], [f64::NAN, 1., 1.]).is_err(),
        a::picture_frame([0.;2], [1.,0.], Some([2.,1e-8]), 1.).is_none(),
        a::lifted_quad([[0.;3];4], 1.).is_none(),
    ].map(f64::from));
}
