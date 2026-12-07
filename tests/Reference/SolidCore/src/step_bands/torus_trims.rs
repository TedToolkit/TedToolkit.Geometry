use solidcore::eval::{CurveEval, SurfaceEval, form};
use solidcore_convert::{curve, surface};
use solidcore_ops::pcurve::{TrimFace, Trims};
use solidcore_record::brep::{Curve2, Surface};

pub(super) struct TorusTrims;

impl Trims for TorusTrims {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        let Surface::Torus { frame, major_radius, tube_start, .. } = face.surface
            else { return Err("Expected a torus trim".into()); };
        let form = surface(face.nurbs.ok_or("Missing torus spline form")?).map_err(|e| e.to_string())?;
        let eval = SurfaceEval::new(&form).map_err(|e| e.to_string())?;
        let x = frame.x_axis;
        let y = frame.y_axis;
        let z = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
        let middle = face.domain.map(|[lo, hi]| (lo + hi) * 0.5);
        face.loops.iter().map(|boundary| boundary.iter().map(|usage| {
            if let Some(exact) = &usage.pcurve {
                return Ok(exact.clone());
            }
            let edge = &face.edges[usage.edge as usize];
            let spatial = curve(edge.nurbs.unwrap_or(edge.curve)).map_err(|e| e.to_string())?;
            let edge_eval = CurveEval::new(&spatial).map_err(|e| e.to_string())?;
            let sample = |t| {
                let p = edge_eval.point(t).ok_or("Missing torus edge point")?;
                let delta = [p.x - frame.origin[0], p.y - frame.origin[1], p.z - frame.origin[2]];
                let [px, py, pz] = [x, y, z].map(|axis| dot(delta, axis));
                let uv = [py.atan2(px), pz.atan2(px.hypot(py) - major_radius) - tube_start].map(form::param);
                Ok(std::array::from_fn(|axis| uv[axis] + 4.0 * ((middle[axis] - uv[axis]) / 4.0).round()))
            };
            let within = |t, uv| {
                let p = edge_eval.point(t).ok_or("Missing torus edge point")?;
                let q = eval.point(uv).ok_or("Torus trim lift outside chart")?;
                Ok(p.distance(q) <= face.tolerance / 8.0)
            };
            let [lo, hi] = edge.interval;
            let mut fit = TrimFit { points: Vec::new(), knots: vec![lo; 4], sample, within };
            fit.append(lo, hi, 0)?;
            fit.knots.push(hi);
            Ok(Curve2::Spline { knots: fit.knots, points: fit.points })
        }).collect()).collect()
    }
}

// Fit the analytical torus-chart projection to the fixture's conic edges, checking each
// accepted cubic against the pinned 3D edge and formed surface.
struct TrimFit<P, Q> {
    points: Vec<[f64; 2]>,
    knots: Vec<f64>,
    sample: P,
    within: Q,
}

impl<P, Q> TrimFit<P, Q>
where P: Fn(f64) -> Result<[f64; 2], String>, Q: Fn(f64, [f64; 2]) -> Result<bool, String>
{
    fn append(&mut self, lo: f64, hi: f64, depth: usize) -> Result<(), String> {
        let at = |s| lo + (hi - lo) * s;
        let p0 = (self.sample)(lo)?;
        let p3 = (self.sample)(hi)?;
        let p = (self.sample)(at(1.0 / 3.0))?;
        let q = (self.sample)(at(2.0 / 3.0))?;
        let c: [f64; 2] = std::array::from_fn(|i| 27.0 * p[i] - 8.0 * p0[i] - p3[i]);
        let d: [f64; 2] = std::array::from_fn(|i| 27.0 * q[i] - p0[i] - 8.0 * p3[i]);
        let p1 = std::array::from_fn(|i| (2.0 * c[i] - d[i]) / 18.0);
        let p2 = std::array::from_fn(|i| (2.0 * d[i] - c[i]) / 18.0);
        for s in [0.0_f64, 0.125, 0.25, 0.5, 0.75, 0.875, 1.0] {
            let t = 1.0 - s;
            let uv = std::array::from_fn(|i| t.powi(3) * p0[i] + 3.0 * t * t * s * p1[i]
                + 3.0 * t * s * s * p2[i] + s.powi(3) * p3[i]);
            if !(self.within)(at(s), uv)? {
                if depth >= 20 {
                    return Err(format!("Torus trim could not be fitted at {}", at(s)));
                }
                self.append(lo, at(0.5), depth + 1)?;
                return self.append(at(0.5), hi, depth + 1);
            }
        }
        if self.points.is_empty() {
            self.points.push(p0);
        }
        self.points.extend([p1, p2, p3]);
        self.knots.extend([hi; 3]);
        Ok(())
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
