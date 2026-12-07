use solidcore::{Vec3, hlr::{HlrError, MAX_ITEMS, Options, Placement, View, hidden_lines, prepare}};
use solidcore_ops::make_sphere;

use super::{projected_track_cuts::rectangle, projected_visibility::drawing_body};

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let view = View { x, y: -y, d: z };
    let place = Placement { body: 0, rotation: [x, y, z], translation: Vec3::ZERO };
    let options = Options::default();
    let panel = [prepare(&rectangle(0., 0., 4., 2.), &options).unwrap()];
    let ordinary = hidden_lines(&panel, &[place], &view, &options, &|| false).unwrap();
    let n = ordinary.stats.tracks;
    let rays = ordinary.stats.rays;
    let draw = |tracks, limit| hidden_lines(&panel, &[place], &view,
        &Options { max_tracks: tracks, max_rays: limit, ..options }, &|| false);
    super::row("projected-budget-panel", [n as f64, rays as f64,
        f64::from(draw(n, rays).is_ok()),
        f64::from(matches!(draw(n - 1, rays), Err(HlrError::Budget("curve")))),
        f64::from(matches!(draw(n, rays - 1), Err(HlrError::Budget("ray")))),
        f64::from(matches!(draw(n, 0), Err(HlrError::Budget("ray")))),
    ]);

    let (ball, _) = make_sphere([0.; 3], 2.).unwrap().to_record().unwrap();
    let sphere = [prepare(&drawing_body(ball), &options).unwrap()];
    let second = Placement { rotation: [y, -x, z], translation: Vec3::new(5., 0., 0.), ..place };
    let repeat = [place, second];
    let exact = Options { max_tracks: 2, ..options };
    let short = Options { max_tracks: 1, ..options };
    let drawing = hidden_lines(&sphere, &repeat, &view, &exact, &|| false).unwrap();
    super::row("projected-budget-repeated-silhouettes", [
        drawing.stats.tracks as f64, drawing.stats.silhouettes as f64,
        f64::from(matches!(hidden_lines(&sphere, &repeat, &view, &short, &|| false), Err(HlrError::Budget("curve")))),
    ]);
    super::row("projected-budget-empty-and-placements", [
        MAX_ITEMS as f64, options.max_tracks as f64, options.max_rays as f64,
        f64::from(hidden_lines(&[], &[], &view, &Options { max_tracks: 0, max_rays: 0, ..options }, &|| false).is_ok()),
        f64::from(matches!(hidden_lines(&panel, &vec![place; MAX_ITEMS + 1], &view, &options, &|| false),
            Err(HlrError::Budget("placement")))),
        f64::from(matches!(hidden_lines(&panel, &[place], &view, &options, &|| true), Err(HlrError::Cancelled))),
    ]);
}
