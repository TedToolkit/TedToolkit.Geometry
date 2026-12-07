use ssi::geom3::V3;
use ssi::shapes::{cone, cylinder, plane};
use ssi::surface3::{NurbsSurf, SurfHit};
use ssi::Patch;

use super::emit;

pub(super) fn run() {
    let ctrl = (0..5).map(|i| (0..4).map(|j| {
        let (x,y) = (f64::from(i)*2., f64::from(j)*2.);
        V3::new(x, y, (x*0.7).sin()*2. + (y*0.9).cos())
    }).collect()).collect::<Vec<_>>();
    let bicubic = NurbsSurf::new(3, 3, &ctrl, None, &[0.,0.,0.,0.,0.4,1.,1.,1.,1.], &[0.,0.,0.,0.,1.,1.,1.,1.]).unwrap();
    assert_eq!(bicubic.span_count(), 2);
    let mut values = Vec::new();
    for k in 0..40 {
        let h = f64::from(k);
        let p = V3::new(4. + 5.*(h*0.37).sin(), 3. + 4.*(h*0.71).cos(), 1. + 3.*(h*1.3).sin());
        values.extend([p.x,p.y,p.z]);
        push_hit(&mut values, bicubic.closest(p, f64::INFINITY), &[0.,1.,0.,1.]);
    }
    emit("ssi-closest-bicubic", &values);

    let x = [1.,0.,0.];
    let y = [0.,1.,0.];
    let flat = plane([0.;3], x, y, [0.,1.], [0.,1.]);
    let target = V3::new(2., 0.25, 0.);
    for (name, limit) in [
        ("ssi-closest-no-limit", f64::INFINITY), ("ssi-closest-zero-limit", 0.), ("ssi-closest-short-limit", 0.9),
        ("ssi-closest-equal-limit", 1.), ("ssi-closest-next-limit", 1.0_f64.next_up()), ("ssi-closest-long-limit", 1.000001),
    ] {
        capture(name, &flat, target, limit);
    }
    capture("ssi-closest-corner", &flat, V3::new(-0.2,1.5,0.75), f64::INFINITY);

    let band = cylinder([0.;3],x,y,1.4,[0.,180.],[0.2,1.7]);
    capture("ssi-closest-radial-interior", &band, V3::new(0.35,2.2,0.88), f64::INFINITY);
    capture("ssi-closest-radial-edge", &band, V3::new(-2.2,-0.35,1.9), f64::INFINITY);
    capture("ssi-closest-period-axis", &band, V3::new(0.,0.,0.88), f64::INFINITY);

    let shell = cone([0.;3], x, y, 30., [0.,2.]);
    capture("ssi-closest-pole", &shell, V3::new(0.,0.,-0.4), f64::INFINITY);
    let point_chart = Patch {
        u_degree:1, v_degree:1, u_count:2, v_count:2,
        poles: vec![[1., -2., 0.5];4], weights:None,
        u_knots: vec![0.,0.,1.,1.], v_knots: vec![0.,0.,1.,1.], analytic:None,
    };
    capture("ssi-closest-point-chart", &point_chart, V3::new(1.3,-2.,0.5), f64::INFINITY);
}

fn capture(name: &str, chart: &Patch, p: V3, cutoff: f64) {
    let surface = chart.nurbs().expect("closest-point reference chart");
    let mut values = vec![p.x, p.y, p.z];
    push_hit(&mut values, surface.closest(p, cutoff), &chart.domain().unwrap());
    emit(name, &values);
}

fn push_hit(out: &mut Vec<f64>, hit: Option<SurfHit>, b: &[f64;4]) {
    let Some(h) = hit else {
        out.push(0.);
        return;
    };
    out.extend([1., h.q.x, h.q.y, h.q.z, h.dist, (h.u-b[0])/(b[1]-b[0]), (h.v-b[2])/(b[3]-b[2]), h.n.x, h.n.y, h.n.z]);
}
