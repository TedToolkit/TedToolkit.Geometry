// Calls the pinned fill_hole_to with separate orders for the rounds and the planes.
use crate::setback_corner::{box_round, emit_net};
use solidcore::{
    Kernel,
    blend::blend_setback::{Face, FillOrders, Round, containment_kept, fill_hole_to},
    math::{Point3, Vec3},
    nurbs::b_spline_surface::{BSplineSurface, SurfParamType},
    surface::{
        procedural_blend::{
            convert::corner_rebuild,
            record::{CornerRecord, NurbsSurfaceRecord, PlaneRecord, SetbackCornerRecord, SetbackRoundRecord,
                SupportKindRecord, SupportRecord},
        },
        surface::Surface,
    },
};
use std::error::Error;

pub(super) fn run() -> Result<(), Box<dyn Error>> {
    std::thread::Builder::new().stack_size(32 * 1024 * 1024)
        .spawn(|| observe().map_err(|err| err.to_string()))?
        .join().map_err(|_| "Hahn setback probe panicked")??;
    Ok(())
}

fn observe() -> Result<(), Box<dyn Error>> {
    let kernel = Kernel::default();
    let axes = [Vec3::new(1., 0., 0.), Vec3::new(0., 1., 0.), Vec3::new(0., 0., 1.)];
    let faces = axes.map(|axis| Face::plane(Point3::ZERO, -axis));
    for (name, round_order, face_order, recharted, reason) in [
        ("eased", 2, 2, false, None),
        ("circular", 1, 1, false, None),
        ("recharted", 1, 1, true, None),
        ("noncircular", 2, 1, false, Some("not a circular arc")),
        ("circular-g2-planes", 1, 2, false, Some("does not meet its faces")),
    ] {
        let mut surfaces = Vec::new();
        for axis in 0..3 {
            let net = box_round(axis, round_order, recharted && axis == 1, recharted)?;
            if reason.is_none() {
                emit_net(&format!("{name}-input-{axis}"), &net)?;
            }
            surfaces.push(Surface::from(net));
        }
        let rounds: Vec<_> = surfaces.iter().enumerate().map(|(i, surface)| {
            let corner_above = recharted && i == 1;
            Round { surface, along: SurfParamType::U, end: if corner_above { 16. } else { 6. }, corner_above }
        }).collect();
        let result = fill_hole_to(&kernel, &faces, &rounds, FillOrders { rounds: 2, faces: face_order }, 1e-9);
        if let Some(message) = reason {
            let refused = result.err().and_then(|error| error.reason);
            super::setback_corner::emit_refusal(name, refused, message)?;
            continue;
        }
        let fill = result.map_err(|error| format!("{name}: {error:?}"))?;
        print!("{name}-cycle\t{}", fill.degree);
        for ((r, f), reversed) in fill.round.iter().zip(&fill.face).zip(&fill.reversed) {
            print!("\t{r}\t{f}\t{}", u8::from(*reversed));
        }
        println!();
        for (index, patch) in fill.patches.iter().enumerate() {
            emit_net(&format!("{name}-patch-{index}"), patch)?;
        }
        if name == "eased" {
            let tolerance = 1e-9;
            let bound = containment_kept(&kernel, &fill, &faces, tolerance)?;
            let mut records = Vec::new();
            for axis in 0..3 {
                records.push(SetbackRoundRecord {
                    surface: SupportRecord::Nurbs { kind: SupportKindRecord::Free, form: form_of(&box_round(axis, 2, false, false)?)? },
                    along_u: true,
                    end: 6.,
                    corner_above: false,
                });
            }
            let rec = SetbackCornerRecord {
                faces: faces.iter().map(|face| PlaneRecord { point: [face.point.x, face.point.y, face.point.z],
                    normal: [face.normal.x, face.normal.y, face.normal.z], quadric: None }).collect(),
                rounds: records, order: 2, tol: tolerance, convex: true, containment: bound,
                patch: 0, net: form_of(&fill.patches[0])?,
            };
            let inside = SetbackCornerRecord { patch: 3, net: form_of(&fill.patches[3])?, ..rec.clone() };
            let mut changed = rec.clone();
            changed.net.points[14][0] += 0.25;
            let decisions = [rec, inside, changed].map(|record| corner_rebuild(&kernel, &CornerRecord::Setback(record)).is_ok());
            if decisions != [true, true, false] {
                return Err(format!("unexpected G2 record rebuild decisions: {decisions:?}").into());
            }
            println!("g2-record\t{bound:.17e}\t{}\t{}\t{}", u8::from(decisions[0]), u8::from(decisions[1]), u8::from(decisions[2]));
        }
    }
    Ok(())
}

pub(super) fn form_of(surface: &BSplineSurface) -> Result<NurbsSurfaceRecord, Box<dyn Error>> {
    let net = surface.gw_nurb().ok_or("missing NURBS form")?;
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for row in net.rows() {
        for point in row {
            points.push([point.x, point.y, point.z]);
            weights.push(point.w);
        }
    }
    Ok(NurbsSurfaceRecord {
        u_degree: net.p().try_into()?, v_degree: net.q().try_into()?,
        u_count: (net.n() + 1).try_into()?, v_count: (net.m() + 1).try_into()?,
        u_knots: net.u_knots().to_vec(), v_knots: net.v_knots().to_vec(), points,
        weights: net.is_rational().then_some(weights),
    })
}
