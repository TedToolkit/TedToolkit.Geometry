use std::error::Error;

use solidcore::{Kernel, Vec3};
use solidcore::error::EntityRef;
use solidcore::geom::{geom_utility::p2::ContinuityType, tol::USE_DEFAULT};
use solidcore::mass::integrator::properties::face_area;
use solidcore::nurbs::{b_spline_surface::BSplineSurface, math::CPoint, srf_basic};
use solidcore::surface::surface::Surface;
use solidcore::topology::brep::{p3::{edit_brep, new_brep}, p8::{FaceBuildEnv, create_faces_from_surface}};
use solidcore_ops::sweep::{Curve, loft_sheet};

use super::{portable_profile_lofts::emit_body, portable_sweep_faces::print_row};

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    let bow = vec![vec![[-4., 0., 0.], [0., 0., 0.], [4., 0., 0.]],
        vec![[-4., 0., -3.], [0., 0., 0.], [4., 0., 3.]]];
    let mut bent = bow.clone();
    bent.push(vec![[-4., 2., -3.], [0., 2., 0.], [4., 2., 3.]]);
    let transposed = (0..3).map(|j| bow.iter().map(|row| row[j]).collect()).collect::<Vec<_>>();
    let simple = |row: Vec<Vec<[f64; 3]>>| -> Result<_, Box<dyn Error>> {
        let u = linear_knots(row.len());
        let v = linear_knots(row[0].len());
        let controls = row.into_iter().map(|line|
            line.into_iter().map(|p| CPoint::from_point(Vec3::from_array(p))).collect()).collect();
        Ok(BSplineSurface::from_nurb(srf_basic::Surface::new(controls, 1, 1, u, v)?, false))
    };
    for (key, form) in [
        ("interior-v", simple(bow.clone())?), ("interior-u", simple(transposed)?),
        ("partial-pole", simple(bent)?), ("horn", torus(2.)?), ("ring", torus(3.)?),
    ] {
        emit_partitions(&format!("natural-faces-{key}"), form).map_err(|failure| format!("{key}: {failure}"))?;
    }

    let sections = bow.into_iter().map(|controls| vec![Curve::Nurbs { degree: 1,
        points: controls.into_iter().map(|[x,y,z]| [x,y,z,1.]).collect(), knots: linear_knots(3) }]).collect::<Vec<_>>();
    let (body, sources) = loft_sheet(&sections, 1)?;
    emit_body("profile-sheet-interior-pole", &body, sources)?;
    Ok(())
}

fn linear_knots(count: usize) -> Vec<f64> {
    if count == 2 { vec![0., 0., 1., 1.] } else { vec![0., 0., 0.5, 1., 1.] }
}

fn torus(major: f64) -> Result<BSplineSurface, Box<dyn Error>> {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let circle = [[1., 0., 1.], [1., 1., w], [0., 1., 1.], [-1., 1., w], [-1., 0., 1.],
        [-1., -1., w], [0., -1., 1.], [1., -1., w], [1., 0., 1.]];
    let net = circle[..3].iter().map(|&[x, y, wx]| circle.iter().map(|&[a, b, wa]| {
        let w = wx * wa;
        let r = major + 2. * a;
        CPoint { x: w * r * x, y: w * r * y, z: 2. * w * b, w }
    }).collect()).collect();
    Ok(BSplineSurface::from_nurb(srf_basic::Surface::new(net, 2, 2, vec![0., 0., 0., 1., 1., 1.],
        vec![0., 0., 0., 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1., 1., 1.])?, true))
}

fn emit_partitions(key: &str, net: BSplineSurface) -> Result<(), Box<dyn Error>> {
    let mut k = Kernel::default();
    k.fixes.keep_exact_pcurves = true;
    let mut b = new_brep(&mut k, USE_DEFAULT, USE_DEFAULT)?;
    let domain = net.natural_uv_domain();
    let faces = edit_brep(&mut k, &mut b, |k, b, scope| {
        let key_of = scope.env.key_of;
        let this_face = |face| key_of(EntityRef::Face(face));
        let mut fenv = FaceBuildEnv { env: scope.env, marks: &mut scope.marks, this_face: &this_face };
        create_faces_from_surface(k, b, Some(Surface::from(net)), &domain, ContinuityType::G1, &mut fenv)
    })?;
    let mut data = vec![faces.len() as f64];
    for face in faces {
        let domain = b.face(face)?.uv_domain;
        data.extend([domain.min().x, domain.min().y, domain.max().x, domain.max().y,
            face_area(&k, &mut b, face, 1e-8)?]);
    }
    print_row(key, data);
    Ok(())
}
