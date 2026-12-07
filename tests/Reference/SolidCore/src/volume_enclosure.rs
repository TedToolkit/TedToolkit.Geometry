use solidcore::{
    Brep, Kernel,
    geom::axis2_placement::Axis2Placement,
    mass::enclosure::{VolumeSign, volume_sign},
    math::{Point2, Vec3},
    nurbs::{b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType},
    primitive::api_primitives::create_box,
    surface::surface::Surface,
};

pub(super) fn run() {
    let mut kernel = Kernel::default();
    let mut rows = Vec::new();
    for (origin, reverse, top_shift) in [
        (Vec3::ZERO, false, 0.),
        (Vec3::new(1e6, -1e6, 1e6), false, 0.),
        (Vec3::ZERO, true, 0.),
        (Vec3::ZERO, false, 0.02),
        (Vec3::ZERO, false, -4.),
    ] {
        let mut body = create_box(&mut kernel, origin, 2., 3., 4.).unwrap();
        if reverse {
            let ids: Vec<_> = body.faceuses().ids().collect();
            for id in ids {
                let side = body.faceuse_mut(id).unwrap();
                side.orientation = if side.orientation == OrientType::Same {
                    OrientType::Opposite
                } else {
                    OrientType::Same
                };
            }
        }
        if top_shift != 0. {
            move_top(&kernel, &mut body, origin.z + 4., top_shift);
        }
        add_volume(&kernel, &mut body, &mut rows);
    }
    let mut warped = create_box(&mut kernel, Vec3::ZERO, 2., 3., 4.).unwrap();
    warp_top(&kernel, &mut warped, 4., 0.2);
    add_volume(&kernel, &mut warped, &mut rows);
    let mut touching = super::body_topology_predicates::touching_boxes();
    add_volume(&kernel, &mut touching, &mut rows);
    super::row("brep-volume-enclosure", rows);
}

fn add_volume(k: &Kernel, body: &mut Brep, rows: &mut Vec<f64>) {
    let (sign, bounds) = match volume_sign(k, body).unwrap() {
        VolumeSign::Positive(bounds) => (1., bounds),
        VolumeSign::Negative(bounds) => (-1., bounds),
        VolumeSign::Undecided(bounds) => (0., bounds),
    };
    rows.extend([sign, bounds.lo, bounds.hi]);
}

fn top_at_height(k: &Kernel, body: &Brep, height: f64) -> solidcore::topology::FaceId {
    *body.face_list().iter().find(|&&face| {
        let f = body.face(face).unwrap();
        f.surface.as_ref().unwrap().evaluate_point(k, f.uv_domain.mid())
            .is_ok_and(|p| (p.z - height).abs() < 1e-7)
    }).unwrap()
}

fn move_top(k: &Kernel, body: &mut Brep, height: f64, shift: f64) {
    let top = top_at_height(k, body, height);
    let mut translation = Axis2Placement::default();
    translation.translate(Vec3::new(0., 0., shift));
    body.face_mut(top).unwrap().surface.as_mut().unwrap().transform(k, &translation, None).unwrap();
}

fn warp_top(k: &Kernel, body: &mut Brep, height: f64, shift: f64) {
    let top = top_at_height(k, body, height);
    let face = body.face(top).unwrap();
    let domain = face.uv_domain;
    let (lo, hi) = (domain.min(), domain.max());
    let surface = face.surface.as_ref().unwrap();
    let eval = |u, v| surface.evaluate_point(k, Point2::new(u, v)).unwrap();
    let spline = BSplineSurface::create_bilinear_surface(
        eval(lo.x, lo.y), eval(hi.x, lo.y), eval(lo.x, hi.y),
        eval(hi.x, hi.y) + Vec3::new(0., 0., shift),
    ).unwrap();
    let mut changed = Surface::from(spline);
    changed.reparameterize(k, &domain).unwrap();
    changed.set_owner(surface.owner());
    body.face_mut(top).unwrap().surface = Some(changed);
}
