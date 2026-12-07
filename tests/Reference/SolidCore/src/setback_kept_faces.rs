// Replays the mixed-convexity step in the pinned blend_setback/saddle.rs tests.
use crate::{setback_corner::emit_net, setback_hahn::form_of};
use solidcore::{
    Kernel,
    blend::blend_setback::{Edge, Face, Round, containment_kept, distances, fill_hole},
    geom::axis2_placement::Axis2Placement,
    math::{Point3, Vec3},
    nurbs::{
        b_spline_curve::KnotType,
        b_spline_surface::{BSplineSurface, BSplineSurfaceForm, CanonicalSurfaceData, SurfParamType},
    },
    surface::{
        procedural_blend::{
            convert::corner_rebuild,
            record::{CornerRecord, PlaneRecord, SetbackCornerRecord, SetbackRoundRecord, SupportKindRecord, SupportRecord},
        },
        surface::Surface,
    },
};
use std::error::Error;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|e| e.to_string()))?
        .join().map_err(|_| "step setback probe panicked")??;
    Ok(())
}

fn observe() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let tol = 1e-9;
    let radius = 2.;
    let faces = [-Vec3::Y, Vec3::Z, Vec3::X].map(|normal| Face::plane(Point3::ZERO, normal));
    let edges = [(Vec3::X, [0, 1]), (Vec3::Y, [1, 2]), (Vec3::Z, [2, 0])]
        .map(|(away, faces)| Edge { away, radius, faces });
    let stations = distances(&faces, &edges).map_err(|err| format!("{err:?}"))?.setbacks;
    let p = Point3::new;
    let nets = [
        step_round(|t| p(t, 0., -radius), |t| p(t, radius, 0.), |t| p(t, 0., 0.), stations[0])?,
        step_round(|t| p(radius, t, 0.), |t| p(0., t, radius), |t| p(0., t, 0.), stations[1])?,
        step_round(|t| p(0., radius, t), |t| p(-radius, 0., t), |t| p(0., 0., t), stations[2])?,
    ];
    let surfaces = nets.each_ref().map(|net| Surface::from(net.clone()));
    let rounds: Vec<_> = surfaces.iter().zip(&stations).map(|(surface, &end)| Round {
        surface, along: SurfParamType::U, end, corner_above: false,
    }).collect();
    let fill = fill_hole(&kernel, &faces, &rounds, 2, tol).map_err(|err| format!("{err:?}"))?;
    let bound = containment_kept(&kernel, &fill, &faces, tol)?;
    if !(bound >= 0. && bound <= tol) {
        return Err(format!("step containment bound {bound}").into());
    }
    print!("cycle\t{}", fill.degree);
    for ((r, f), reversed) in fill.round.iter().zip(&fill.face).zip(&fill.reversed) {
        print!("\t{r}\t{f}\t{}", u8::from(*reversed));
    }
    println!();
    print!("planes");
    for f in &faces {
        print!("\t{}\t{}\t{}", f.normal.x, f.normal.y, f.normal.z);
    }
    println!();
    for (i, net) in nets.iter().enumerate() {
        emit_net(&format!("round-{i}"), net)?;
        println!("station-{i}\t{:.17e}", stations[i]);
    }
    for (i, net) in fill.patches.iter().enumerate() {
        emit_net(&format!("patch-{i}"), net)?;
    }

    for (label, plane, displacement, finite) in [
        ("past-z-plane-rails", 1, Vec3::new(4., 4., 0.), false),
        ("past-x-plane-rails", 2, Vec3::new(0., 4., 4.), false),
        ("past-y-plane", 0, Vec3::new(0., -4., 0.), true),
    ] {
        let i = fill.face.iter().position(|&f| f == plane).ok_or("missing support plane in cycle")? + 3;
        let mut changed = fill.clone();
        changed.patches[i].transform(&Axis2Placement::new(displacement, Vec3::X, Vec3::Y), None)?;
        let result = containment_kept(&kernel, &changed, &faces, tol)?;
        if result.is_finite() != finite || !(result > tol) {
            return Err(format!("{label}: unexpected containment bound {result}").into());
        }
        println!("{label}\t{i}\t{}\t{}\t{}\t{}\t{:.17e}", displacement.x, displacement.y, displacement.z,
            u8::from(finite), if finite { result } else { 0. });
    }

    let record = SetbackCornerRecord {
        faces: faces.iter().map(|face| PlaneRecord { point: [0.; 3],
            normal: [face.normal.x, face.normal.y, face.normal.z], quadric: None }).collect(),
        rounds: nets.iter().zip(&stations).map(|(net, &end)| Ok(SetbackRoundRecord {
            surface: SupportRecord::Nurbs { kind: SupportKindRecord::Free, form: form_of(net)? },
            along_u: true, end, corner_above: false,
        })).collect::<Result<Vec<_>, Box<dyn Error>>>()?,
        order: 2, tol, convex: true, containment: bound, patch: 0, net: form_of(&fill.patches[0])?,
    };
    let interior = SetbackCornerRecord { patch: 4, net: form_of(&fill.patches[4])?, ..record.clone() };
    let mut deformed = interior.clone();
    deformed.net.points[11][0] += 0.125;
    let decisions = [record, interior, deformed].map(|r| corner_rebuild(&kernel, &CornerRecord::Setback(r)).is_ok());
    if decisions != [true, true, false] {
        return Err(format!("unexpected step record rebuild decisions: {decisions:?}").into());
    }
    println!("accepted\t{bound:.17e}\t{}\t{}\t{}", u8::from(decisions[0]), u8::from(decisions[1]), u8::from(decisions[2]));
    Ok(())
}

fn step_round(first: impl Fn(f64) -> Point3, last: impl Fn(f64) -> Point3, edge: impl Fn(f64) -> Point3, start: f64)
    -> Result<BSplineSurface, Box<dyn Error>>
{
    let mut points = Vec::new();
    for t in [start, start + 10.] {
        let (a, b, e) = (first(t), last(t), edge(t));
        points.extend([a, (a + e) * 0.5, e, e, (e + b) * 0.5, b]);
    }
    let weights = [1., 0.4, 0.1, 0.1, 0.4, 1.].repeat(2);
    Ok(BSplineSurface::create_canonical(&CanonicalSurfaceData {
        u_degree: 1, v_degree: 5, control_points: &points, form: BSplineSurfaceForm::Unspecified,
        u_multiplicities: &[2, 2], v_multiplicities: &[6, 6], u_knots: &[start, start + 10.],
        v_knots: &[0., 1.], knot_type: KnotType::Unspecified, weights: Some(&weights), uv_domain: None,
    })?)
}
