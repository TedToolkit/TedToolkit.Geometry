use solidcore::{
    Kernel, Result,
    curve::curve::Curve,
    geom::{extent2d::Extent2d, tol::USE_DEFAULT, vector2d::Vec2},
    math::Vec3,
    nurbs::{
        b_spline_curve::BSplineCurve, b_spline_surface::BSplineSurface, b_spline_surface_n_lib::p2::OrientType,
        crv_basic, math::{CPoint, NOW}, srf_basic,
    },
    surface::surface::Surface,
    topology::{
        Brep, FaceId,
        brep::{p2::ArenaNotifyState, p3::new_brep, p7::{FaceCurvesInput, make_face_with_curves}},
        brep_cache::{CacheObject, arena_identity},
        face::p2::create_curves_by_trimming,
    },
};

const TOL: f64 = 1e-6;

fn main() -> Result<()> {
    let mut kernel = Kernel::default();
    let (mut brep, face, surface, bounds) = holed_bowl(&mut kernel)?;
    let mut trim = |name: &str, spatial: Vec<Curve>, parameters: Vec<Curve>| -> Result<()> {
        let spatial: Vec<_> = spatial.into_iter().map(Some).collect();
        let parameters: Vec<_> = parameters.into_iter().map(Some).collect();
        let result = create_curves_by_trimming(&kernel, &mut brep, face,
            Some(TOL), Some(&spatial), Some(&parameters), true, true)?;
        let curves = result.curves_3d.unwrap();
        let params = result.uv_curves.unwrap();
        assert_eq!(curves.len(), params.len(), "{name}");
        println!("{name}-count\t{}", curves.len());
        for (i, (curve, uv)) in curves.iter().zip(&params).enumerate() {
            let uv = uv.as_ref().unwrap();
            let range = uv.natural_interval();
            assert_eq!(range, curve.natural_interval(), "{name}");
            print!("{name}-{i}\t{:.17e}\t{:.17e}", range.min(), range.max());
            for t in [range.min(), (range.min() + range.max()) / 2., range.max()] {
                let u = uv.evaluate_point(&kernel, t)?;
                let p = curve.evaluate_point(&kernel, t)?;
                let lift = surface.evaluate_point(&kernel, Vec2::new(u.x, u.y))?;
                print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
                    u.x, u.y, p.x, p.y, p.z, lift.x, lift.y, lift.z);
            }
            println!();
        }
        Ok(())
    };
    let (spatial, params) = surface.create_silhouette_curves(&kernel, &bounds,
        Vec3::new(1., 2., 3.), false, Some(TOL), Some(0.1))?;
    trim("silhouette", spatial, params)?;
    let (crossing, params) = pair((0., 0.75), (1., 0.25))?;
    trim("crossing", vec![crossing], vec![params])?;
    let (hole, params) = pair((0.45, 0.5), (0.55, 0.5))?;
    trim("hole", vec![hole], vec![params])?;
    Ok(())
}

pub(crate) fn holed_bowl(kernel: &mut Kernel) -> Result<(Brep, FaceId, Surface, Extent2d)> {
    bowl_in_chart(kernel, [0.08, 0.08, 0.92, 0.92], true, false)
}

pub(crate) fn bowl_in_chart(kernel: &mut Kernel, outer: [f64; 4], with_hole: bool, remapped: bool)
    -> Result<(Brep, FaceId, Surface, Extent2d)>
{
    bowl_with_warp(kernel, outer, with_hole, remapped, false)
}

pub(crate) fn bowl_with_warp(kernel: &mut Kernel, outer: [f64; 4], with_hole: bool, remapped: bool, projective: bool)
    -> Result<(Brep, FaceId, Surface, Extent2d)>
{
    let (u0, v0, u1, v1) = if remapped { (2., -3., 6., 1.) } else { (0., 0., 1., 1.) };
    let bounds = Extent2d::from_bounds(u0, v0, u1, v1);
    let mut controls = Vec::new();
    for i in 0..=2 {
        controls.push((0..=2).map(|j| {
            let (x, y) = if remapped { (j, 2 - i) } else { (i, j) };
            let point = Vec3::new(x as f64 / 2., y as f64 / 2., f64::from((x == 2) as u8 + (y == 2) as u8));
            let weight = if projective { 2_f64.powi(i) * 3_f64.powi(j) } else { NOW };
            CPoint::weighted(point, weight)
        }).collect());
    }
    let knots = |a, b| vec![a, a, a, b, b, b];
    let surface = Surface::from(BSplineSurface::from_nurb(
        srf_basic::Surface::new(controls, 2, 2, knots(u0, u1), knots(v0, v1))?, false));

    let [x0, y0, x1, y1] = outer;
    let mut loops = vec![[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]];
    if with_hole {
        loops.push([(0.42, 0.40), (0.42, 0.60), (0.58, 0.60), (0.58, 0.40)]);
    }
    let mut curves = Vec::new();
    let mut trims = Vec::new();
    for loop_uv in &loops {
        for i in 0..4 {
            let (curve, uv) = pair_in_chart(loop_uv[i], loop_uv[(i + 1) % 4], remapped, projective)?;
            curves.push(Some(curve));
            trims.push(uv);
        }
    }
    let input = FaceCurvesInput {
        loops: vec![4; loops.len()], curves_3d: Some(curves), uv_curves: Some(trims),
        orientations: vec![OrientType::Same; 4 * loops.len()], loop_points: vec![],
    };
    let mut brep = new_brep(kernel, USE_DEFAULT, USE_DEFAULT)?;
    let region = brep.infinite_region();
    let mut notify = ArenaNotifyState::new(&brep);
    let face = make_face_with_curves(kernel, &mut brep, region, input, surface.clone(), &bounds, OrientType::Same,
        None, &|face| arena_identity(CacheObject::Face(face)), &mut notify.env(None))?
        .face.expect("expected a holed face");
    Ok((brep, face, surface, bounds))
}

pub(crate) fn pair(a: (f64, f64), b: (f64, f64)) -> Result<(Curve, Curve)> {
    pair_in_chart(a, b, false, false)
}

fn pair_in_chart(a: (f64, f64), b: (f64, f64), remapped: bool, projective: bool) -> Result<(Curve, Curve)> {
    let (u0, v0) = a;
    let (u1, v1) = b;
    let spatial = spline(vec![
        CPoint::new(u0, v0, u0 * u0 + v0 * v0, NOW),
        CPoint::new((u0 + u1) / 2., (v0 + v1) / 2., u0 * u1 + v0 * v1, NOW),
        CPoint::new(u1, v1, u1 * u1 + v1 * v1, NOW),
    ], 2, 3)?;
    if projective {
        let parameter = spline([a, b].into_iter().map(|(x, y)| {
            let [u, v] = [1. - y, x];
            let [wu, wv] = [1. - 0.5 * u, 1. - 2. / 3. * v];
            let point = Vec3::new(2. + 2. * u / wu, -3. + 4. * v / 3. / wv, 0.);
            CPoint::weighted(point, if v0 != v1 { wu } else { wv })
        }).collect(), 1, 2)?;
        return Ok((spatial, parameter));
    }
    let parameter = spline((0..=3).map(|i| {
        let f = f64::from(i) / 3.;
        let (x, y) = (u0 + f * (u1 - u0), v0 + f * (v1 - v0));
        let (u, v) = if remapped { (6. - 4. * y, -3. + 4. * x) } else { (x, y) };
        CPoint::new(u, v, 0., NOW)
    }).collect(), 3, 2)?;
    Ok((spatial, parameter))
}

fn spline(points: Vec<CPoint>, degree: usize, dimension: u64) -> Result<Curve> {
    let knots = [vec![0.; degree + 1], vec![1.; degree + 1]].concat();
    Ok(Curve::from(BSplineCurve::from_nurb(crv_basic::Curve::new(points, degree, knots)?, dimension, false)))
}
