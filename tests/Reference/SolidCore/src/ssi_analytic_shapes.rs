use ssi::geom3::{Frame, V3};
use ssi::shapes::{cone, cylinder, plane, sphere, torus};

use super::emit;

pub(super) fn run() {
    let frame = Frame { o: V3::new(-3.25, 1.9, 5.7), x: V3::new(0.8, 0.6, 0.), z: V3::new(0.36, -0.48, 0.8) };
    let arr = |v: V3| [v.x, v.y, v.z];
    let (o, x, y) = (arr(frame.o), arr(frame.x), arr(frame.y()));
    let skew_x = arr(frame.x * 2.);
    let skew_y = arr(frame.x * 0.35 + frame.y() * 1.3);
    for (name, patch) in [
        ("ssi-shape-plane", plane(o, skew_x, skew_y, [-1.1, 2.4], [0.2, 1.9])),
        ("ssi-shape-cylinder", cylinder(o, x, y, 1.3, [-30., 110.], [-0.25, 1.75])),
        ("ssi-shape-cone", cone(o, x, y, 27., [0., 2.5])),
        ("ssi-shape-sphere", sphere(o, x, y, 2., [20., 145.], [-90., 90.])),
        ("ssi-shape-torus", torus(o, x, y, 2.2, 0.37, [-40., 120.], [-55., 115.])),
    ] {
        let native = patch.nurbs().expect("build the reference chart");
        let cells = patch.bezier_pieces(0).expect("build the reference Bézier cells");
        let [u0,u1,v0,v1] = patch.domain().unwrap();
        let mut values = vec![patch.u_degree as f64, patch.v_degree as f64, patch.u_count as f64, patch.v_count as f64,
            u0, u1, v0, v1, cells.len() as f64];
        values.extend(patch.closed().map(flag));
        values.push(flag(patch.has_collapsed_edge()));
        for cell in cells {
            values.extend([(cell.u0-u0)/(u1-u0), (cell.v0-v0)/(v1-v0), (cell.u1-u0)/(u1-u0), (cell.v1-v0)/(v1-v0)]);
            for h in &cell.c {
                values.extend([h[0]/h[3], h[1]/h[3], h[2]/h[3], h[3]]);
            }
        }
        for (s,t) in [(0.,0.), (0.21,0.17), (0.51,0.44), (0.8,0.96), (1.,1.)] {
            let e = native.eval(u0+s*(u1-u0), v0+t*(v1-v0)).expect("evaluate the reference chart");
            values.extend([s,t]);
            for v in [e.p, e.ps*(u1-u0), e.pt*(v1-v0)] {
                values.extend(arr(v));
            }
        }
        emit(name, &values);
    }
}

fn flag(value: bool) -> f64 { if value { 1. } else { 0. } }
