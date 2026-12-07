use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use solidcore::{Vec3, hlr::{Drawing, HlrError, Options, Placement, View, Workers, hidden_lines_on, prepare}};
use solidcore_ops::make_sphere;

use super::{projected_track_cuts::rectangle, projected_visibility::drawing_body};

pub(super) fn run() {
    let x = Vec3::new(1., 0., 0.);
    let y = Vec3::new(0., 1., 0.);
    let z = Vec3::new(0., 0., 1.);
    let view = View { x, y: -y, d: z };
    let place = |body, x| Placement { body, rotation: [Vec3::new(1., 0., 0.), y, z],
        translation: Vec3::new(x, 0., 0.) };
    let options = Options::default();
    let panel = prepare(&rectangle(0., 0., 4., 2.), &options).unwrap();
    let (sphere, _) = make_sphere([0.; 3], 2.).unwrap().to_record().unwrap();
    let definitions = [panel, prepare(&drawing_body(sphere), &options).unwrap()];
    let scene = [place(0, 0.), place(0, 0.), place(1, 8.)];
    let workers = ScopedWorkers::default();
    let never = || false;
    let draw = |threads, cancel: &(dyn Fn() -> bool + Sync)| hidden_lines_on(&definitions, &scene, &view,
        &Options { threads, ..options }, cancel, &workers);
    let first = draw(1, &never).unwrap();
    let serial_started = workers.calls.load(Ordering::Relaxed);
    let second = draw(4, &never).unwrap();
    let parallel_started = workers.calls.load(Ordering::Relaxed);
    let caller = thread::current().id();
    let cancelled = draw(4, &|| thread::current().id() != caller);
    super::row("projected-workers-mixed", [
        first.lines.len() as f64, first.stats.silhouettes as f64, first.stats.covered_pieces as f64,
        f64::from(drawing(&first) == drawing(&second)), serial_started as f64,
        f64::from(parallel_started > 0), f64::from(matches!(cancelled, Err(HlrError::Cancelled))),
    ]);

    let panels = [place(0, 0.), place(0, 8.), place(0, 16.), place(0, 24.)];
    let draw_panels = |o| hidden_lines_on(&definitions[..1], &panels, &view, &o, &never, &workers);
    let base = draw_panels(Options { threads: 1, ..options }).unwrap();
    let (tracks, rays) = (base.stats.tracks, base.stats.rays);
    let mut row = vec![tracks as f64, rays as f64];
    for threads in [1, 4] {
        let exact = Options { threads, max_tracks: tracks, max_rays: rays, ..options };
        row.extend([
            f64::from(draw_panels(exact).is_ok()),
            f64::from(matches!(draw_panels(Options { max_tracks: tracks - 1, ..exact }), Err(HlrError::Budget("curve")))),
            f64::from(matches!(draw_panels(Options { max_rays: rays - 1, ..exact }), Err(HlrError::Budget("ray")))),
        ]);
    }
    super::row("projected-workers-limits", row);
}

fn drawing(value: &Drawing) -> String {
    format!("{:?} {:?} {}", value.lines, value.unsupported, value.stats.rays)
}

#[derive(Default)]
struct ScopedWorkers {
    calls: AtomicUsize,
}

impl Workers for ScopedWorkers {
    fn run(&self, count: usize, work: &(dyn Fn() + Sync)) -> bool {
        self.calls.fetch_add(1, Ordering::Relaxed);
        thread::scope(|scope| {
            let tasks: Vec<_> = (0..count).map(|_| scope.spawn(work)).collect();
            for task in tasks {
                let _ = task.join();
            }
        });
        true
    }
}
