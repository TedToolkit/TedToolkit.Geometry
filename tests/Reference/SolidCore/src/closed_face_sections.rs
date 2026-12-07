use solidcore::{
    Kernel, Point3,
    blend::fillet_section::certificate::NurbsCurve,
    curve::{curve::Curve, ellipse::{Ellipse, EllipseOptions}},
    geom::{extent1d::Extent1d, tol::USE_DEFAULT},
    mass::loop_area::{LoopAreaSign, loop_area_sign},
    nurbs::b_spline_surface_n_lib::p2::OrientType,
    topology::{brep::{p3::{new_brep, with_kernel_callbacks}, p5::{EdgeInFace, make_edge_in_face},
        p9::make_vertex_loop, sheet::face_on}, face::p4::{edges, upward_loopuses}},
};

pub(super) fn capture(k: &mut Kernel) {
    imprint_circle(k, OrientType::Same, "forward");
    imprint_circle(k, OrientType::Opposite, "reverse");
    signed_loop_area(k);
}

fn imprint_circle(k: &mut Kernel, direction: OrientType, name: &str) {
    let plane = solidcore_record::brep::Surface::Plane { origin: [0.; 3], u_axis: [1., 0., 0.], v_axis: [0., 1., 0.] };
    let eval = solidcore_convert::surface(&plane).unwrap();
    let (support, bounds) = solidcore::surface::from_parameters::from_parameters(k, &eval, [[-2., 2.], [-2., 2.]]).unwrap();
    let mut body = new_brep(k, USE_DEFAULT, USE_DEFAULT).unwrap();
    face_on(k, &mut body, support, &bounds).unwrap();
    body.set_editing_enabled(true);
    let face = body.face_list()[0];
    let (_, vertex) = with_kernel_callbacks(k, &mut body, |_, b, env| {
        make_vertex_loop(b, face, Point3::new(1., 0., 0.), OrientType::Opposite, env)
    }).unwrap();
    let circle = Ellipse::new_circle(k, Point3::ZERO, Point3::new(1., 0., 0.), Point3::new(0., 1., 0.),
        Extent1d::from_min_max(0., 360.), 1., &EllipseOptions::default()).unwrap();
    let curve = Curve::from(circle);
    let interval = curve.natural_interval();
    let mut made = EdgeInFace::default();
    make_edge_in_face(k, &mut body, true, Some(face), Some(vertex), Some(vertex), curve, None, interval,
        direction, 1e-5, &mut made, None).unwrap();
    assert!(made.face.is_some());
    let edge = body.edge(made.edge.unwrap()).unwrap();
    let mut regions: Vec<_> = body.face_list().iter().map(|&f| (
        upward_loopuses(&body, f, false, None).unwrap().len(), edges(&body, f, None, false, None).unwrap().len())).collect();
    regions.sort_unstable();
    let mut row = vec![body.face_list().len() as f64, body.vertex_list().len() as f64, body.edge_list().len() as f64,
        edge.edgeuses.len() as f64 / 2.];
    for (loops, edges) in regions {
        row.extend([loops as f64, edges as f64]);
    }
    super::super::row(&format!("closed-face-section-{name}"), row);
}

fn signed_loop_area(k: &Kernel) {
    let corners = [[1e6, 1e6], [1e6 + 4., 1e6], [1e6 + 4., 1e6 + 4.], [1e6, 1e6 + 4.]];
    let sides: Vec<_> = (0..4).map(|i| line(corners[i], corners[(i + 1) % 4])).collect();
    let outer = quarter(1e4 + 1e-3);
    let inner = quarter(1e4);
    let bottom = line([1e4, 0.], [1e4 + 1e-3, 0.]);
    let left = line([0., 1e4 + 1e-3], [0., 1e4]);
    for (name, curves) in [
        ("translated-square", sides.iter().map(|side| (side, true)).collect()),
        ("thin-quarter-annulus", vec![(&bottom, true), (&outer, true), (&left, true), (&inner, false)]),
        ("retraced-arc", vec![(&outer, true), (&outer, false)]),
    ] {
        let reversed: Vec<_> = curves.iter().rev().map(|&(curve, sense)| (curve, !sense)).collect();
        for (direction, loop_) in [("forward", curves), ("reverse", reversed)] {
            let (sign, enclosure) = match loop_area_sign(k, &loop_).unwrap() {
                LoopAreaSign::Positive(a) => (1., a),
                LoopAreaSign::Negative(a) => (-1., a),
                LoopAreaSign::Undecided(a) => (0., a),
            };
            super::super::row(&format!("uv-loop-area-{name}-{direction}"), vec![sign, enclosure.lo, enclosure.hi]);
        }
    }

    fn line(a: [f64; 2], b: [f64; 2]) -> NurbsCurve {
        NurbsCurve { p: 1, n: 2, u: vec![0., 0., 1., 1.], pw: vec![a[0], a[1], 0., 1., b[0], b[1], 0., 1.] }
    }

    fn quarter(radius: f64) -> NurbsCurve {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        NurbsCurve { p: 2, n: 3, u: vec![0., 0., 0., 1., 1., 1.],
            pw: vec![radius, 0., 0., 1., radius * w, radius * w, 0., w, 0., radius, 0., 1.] }
    }
}
