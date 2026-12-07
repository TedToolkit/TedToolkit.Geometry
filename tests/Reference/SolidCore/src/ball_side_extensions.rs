use solidcore::{
    Kernel, Result,
    math::Vec3,
    nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic},
    surface::{
        ball_patch::BallPatch,
        extend::{Continuity, SideExtension},
        side::BoxSide,
        surface::{Surface, SurfaceKind},
    },
};
use std::f64::consts::FRAC_1_SQRT_2;

fn main() -> Result<()> {
    let kernel = Kernel::default();
    let center = Vec3::new(1., -2., 0.5);
    for (name, origin, sides, distance, swapped) in [
        ("all-small", center, &BoxSide::ALL[..], 0.1, false),
        ("all-caps", center, &BoxSide::ALL[..], 100., false),
        ("far-small", Vec3::new(1e5, 1e5, 0.), &[BoxSide::UMin][..], 1e-3, false),
        ("tiny", center, &[BoxSide::UMax][..], 1e-12, false),
        ("swapped-caps", center, &BoxSide::ALL[..], 100., true),
        ("short-shoulder-cap", center, &[BoxSide::UMin][..], 100., false),
    ] {
        let patch = triangle(origin, swapped, name == "short-shoulder-cap")?;
        let source = Surface::from(patch);
        let grown = source.extended_sides(&kernel, sides, Continuity::Ruled, distance)?;
        let SurfaceKind::BallPatch(result) = grown.surface.kind() else { panic!("expected a ball patch") };
        assert_eq!(result.centre(), origin);
        assert_eq!(result.radius(), 2.);
        print!("{name}");
        emit([grown.source, grown.extension]);
        for side in grown.sides {
            emit(match side {
                SideExtension::NotAsked => [0., 0., 0.],
                SideExtension::Extended(a) => [1., a.enclosure.lower, a.enclosure.upper],
                SideExtension::Collapsed => [3., 0., 0.],
                SideExtension::UpToLimit(a) => [6., a.enclosure.lower, a.enclosure.upper],
                SideExtension::Unchanged => [7., 0., 0.],
                other => panic!("unexpected ball state {other:?}"),
            });
        }
        let domain = grown.surface.natural_uv_domain_with_nurb(&kernel)?;
        emit([domain.min().x, domain.min().y, domain.max().x, domain.max().y]);
        for side in BoxSide::ALL {
            let point = grown.surface.evaluate_point(&kernel, side.point(&domain, 0.5))? - origin;
            emit([point.x, point.y, point.z]);
        }
        println!();
    }
    Ok(())
}

// Inverse stereographic sector of a symmetric spherical triangle with pole +X.
fn triangle(center: Vec3, swapped: bool, short: bool) -> Result<BallPatch> {
    let (t, mid, w) = if short {
        let theta = 1.1_f64;
        let t = (theta * 0.5).tan();
        let k = 1. / theta.tan();
        let cosine = (2. * k * (k + t)) / ((k + t) * (k + t) + k * k);
        let w = ((1. + cosine) * 0.5).sqrt();
        (t, -k + (2. * k + t) / (1. + cosine), w)
    } else {
        (1., 1., FRAC_1_SQRT_2)
    };
    let rows = [[(t, 0., 1.), (0., 0., 1.)], [(w * mid, w * mid, w), (0., 0., w)], [(0., t, 1.), (0., 0., 1.)]];
    let bin2 = [1., 2., 1.];
    let bin4 = [1., 4., 6., 4., 1.];
    let controls: Vec<Vec<_>> = (0_usize..5).map(|u| (0_usize..3).map(|v| {
        let mut numerator = Vec3::ZERO;
        let mut weight = 0.;
        for i in u.saturating_sub(2)..=u.min(2) {
            for j in v.saturating_sub(1)..=v.min(1) {
                // In the public chart V=0 is the pole.
                let (a, b, t) = rows[i][1 - j];
                let (c, d, s) = rows[u - i][1 - (v - j)];
                let blend = bin2[i] * bin2[u - i] / bin4[u] / bin2[v];
                let radial = a * c + b * d;
                numerator += Vec3::new(t * s - radial, a * s + c * t, b * s + d * t) * blend;
                weight += (t * s + radial) * blend;
            }
        }
        let point = center + numerator * (2. / weight);
        CPoint::new(point.x * weight, point.y * weight, point.z * weight, weight)
    }).collect()).collect();
    let u = vec![0., 0., 0., 0., 0., 1., 1., 1., 1., 1.];
    let v = vec![0., 0., 0., 1., 1., 1.];
    let net = if swapped {
        let rows = (0..3).map(|j| (0..5).map(|i| controls[i][j]).collect()).collect();
        srf_basic::Surface::new(rows, 2, 4, v, u)?
    } else {
        srf_basic::Surface::new(controls, 4, 2, u, v)?
    };
    BallPatch::create_certified(&BSplineSurface::from_nurb(net, true), center, 2.)
}

fn emit<const N: usize>(values: [f64; N]) {
    for value in values {
        print!("\t{value:.17e}");
    }
}
