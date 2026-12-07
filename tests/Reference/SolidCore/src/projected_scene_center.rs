use solidcore::{Vec3, hlr::{Drawing, HlrError, Options, Placement, View, hidden_lines, prepare}};
use solidcore_ops::make_cylinder;

use super::{projected_track_cuts::rectangle, projected_visibility::drawing_body};

pub(super) fn run() {
    let place = Placement {
        body: 0,
        rotation: [Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)],
        translation: Vec3::ZERO,
    };
    let view = View::new(Vec3::new(-1., -0.7, -0.4), Vec3::new(0., 0., 1.)).unwrap();
    let options = Options::default();
    let (cylinder, _) = make_cylinder([0.; 3], 10., 30.).unwrap().to_record().unwrap();
    let cylinder = drawing_body(cylinder);
    let definition = [prepare(&cylinder, &options).unwrap()];
    let base = hidden_lines(&definition, &[place], &view, &options, &|| false).unwrap();
    for distance in [1e5, 1e7] {
        let translation = Vec3::new(distance, 2. * distance, -3. * distance);
        let shift = view.screen(translation);
        let placed = hidden_lines(&definition, &[Placement { translation, ..place }], &view, &options, &|| false).unwrap();
        let moved = cylinder.moved([translation.x, translation.y, translation.z]).unwrap();
        let moved = [prepare(&moved, &options).unwrap()];
        let modeled = hidden_lines(&moved, &[place], &view, &options, &|| false).unwrap();
        let (match_placed, error_placed) = compare(&base, &placed, shift);
        let (match_modeled, error_modeled) = compare(&base, &modeled, shift);
        super::row(&format!("projected-center-{distance}"), [
            view.x.x, view.x.y, view.x.z, view.y.x, view.y.y, view.y.z, shift[0], shift[1],
            base.lines.len() as f64, f64::from(match_placed), error_placed, f64::from(match_modeled), error_modeled,
        ]);
    }

    let panel = [prepare(&rectangle(0., 0., 4., 2.), &options).unwrap()];
    let accepted = |x| hidden_lines(&panel, &[place, Placement { translation: Vec3::new(x, 0., 0.), ..place }],
        &view, &options, &|| false);
    super::row("projected-center-extent", [
        f64::from(accepted(1e11).is_ok()),
        f64::from(accepted(-1e11).is_ok()),
        f64::from(matches!(accepted(1e12), Err(HlrError::Invalid("scene extent")))),
        f64::from(matches!(accepted(-2e12), Err(HlrError::Invalid("scene extent")))),
        f64::from(matches!(accepted(1e200), Err(HlrError::Invalid("scene extent")))),
    ]);
}

fn compare(base: &Drawing, shifted: &Drawing, offset: [f64; 2]) -> (bool, f64) {
    let mut same = base.lines.len() == shifted.lines.len() && base.unsupported == shifted.unsupported;
    let mut error = 0_f64;
    for (a, b) in base.lines.iter().zip(&shifted.lines) {
        same &= a.placement == b.placement && a.source == b.source && a.pieces.len() == b.pieces.len();
        for (p, q) in a.pieces.iter().zip(&b.pieces) {
            same &= p.visibility == q.visibility && p.covered == q.covered && p.geometry.len() == q.geometry.len();
            for (g, h) in p.geometry.iter().zip(&q.geometry) {
                for t in [0., 0.5, 1.] {
                    let (u, v) = (g.point_at(t), h.point_at(t));
                    error = error.max((v.x - offset[0] - u.x).hypot(v.y - offset[1] - u.y));
                }
            }
        }
    }
    (same, error)
}
