use solidcore::nurbs::{
    crv_basic::Curve,
    math::{CPoint, NOW},
    nurbs_crv::crv_split,
    nurbs_srf::srf_piece_box,
    srf_basic::Surface,
};

const U_KNOTS: [f64; 9] = [0., 0., 0., 0., 0.4, 1., 1., 1., 1.];
const V_KNOTS: [f64; 7] = [0., 0., 0., 0.5, 1., 1., 1.];

pub(super) fn run() {
    for (name, rational) in [("polynomial", false), ("rational", true)] {
        let s = make_surface(rational, 1.);
        let mut row = Vec::new();
        for (u, v) in [
            ((0., 1.), (0., 1.)), ((0.1, 0.3), (0.1, 0.4)),
            ((0.3, 0.7), (0.2, 0.9)), ((0.4, 0.5), (0.5, 0.75)),
            ((0., 0.2), (0.6, 1.)), ((0.9, 1.), (0., 0.05)),
            ((0.44999, 0.45001), (0.54999, 0.55001)),
        ] {
            let b = srf_piece_box(&s, u, v).unwrap();
            let lo = b.min();
            let hi = b.max();
            row.extend([u.0, v.0, u.1, v.1, lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]);
        }
        super::row(&format!("surface-piece-bounds-{name}"), row);
    }
    let mut open = make_surface(false, 1.);
    open.u_knots_mut()[0] = -0.5;
    let s = make_surface(true, 1.);
    let invalid = [
        srf_piece_box(&s, (0.2, 0.2), (0.1, 0.4)),
        srf_piece_box(&s, (-0.01, 0.4), (0.1, 0.4)),
        srf_piece_box(&open, (0.1, 0.4), (0.1, 0.4)),
        srf_piece_box(&make_surface(true, 0.), (0.1, 0.4), (0.1, 0.4)),
        srf_piece_box(&make_surface(true, -1.), (0.1, 0.4), (0.1, 0.4)),
    ];
    super::row("surface-piece-bounds-invalid", invalid.into_iter().map(|b| u8::from(b.is_some()) as f64));

    let c = Curve::new((0..5).map(|i| {
        let w = 0.5 + f64::from(i % 3) * 0.25;
        CPoint::new(w * f64::from(i), w * f64::from(i % 2) * 2., w * f64::from(i % 3), w)
    }).collect(), 3, U_KNOTS.to_vec()).unwrap();
    let mut row = Vec::new();
    for (a, b) in [(0., 1.), (0.3, 0.7), (0.4, 0.9), (0., 0.04), (0.83, 1.)] {
        let mut piece = c.clone();
        if a > 0. {
            piece = crv_split(&piece, a).unwrap().1;
        }
        if b < 1. {
            piece = crv_split(&piece, b).unwrap().0;
        }
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in piece.cpts() {
            let p = p.to_euclid();
            for (i, value) in [p.x, p.y, p.z].into_iter().enumerate() {
                lo[i] = lo[i].min(value);
                hi[i] = hi[i].max(value);
            }
        }
        row.extend([a, b]);
        row.extend(lo);
        row.extend(hi);
    }
    super::row("curve-piece-bounds-rational", row);
}

fn make_surface(rational: bool, last_weight: f64) -> Surface {
    let rows = (0..5).map(|i| (0..4).map(|j| {
        let (x, y, z) = (f64::from(i), f64::from(j), f64::from((i * j) % 3) * 0.5);
        if !rational {
            return CPoint::new(x, y, z, NOW);
        }
        let w = if i == 4 && j == 3 { last_weight } else { 0.5 + f64::from((i + 2 * j) % 4) * 0.25 };
        CPoint::new(x * w, y * w, z * w, w)
    }).collect()).collect();
    Surface::new(rows, 3, 2, U_KNOTS.to_vec(), V_KNOTS.to_vec()).unwrap()
}
