use solidcore::{
    Kernel,
    heal::face_props::{FaceProps, HealerOpType},
    nurbs::b_spline_surface_n_lib::p2::OrientType,
    topology::brep::p1::HealLoopHandle,
};

#[allow(dead_code)]
mod face_loop_validation;
mod face_loop_bands;
mod face_loop_torus;
mod periodic_surface_parameters;
mod uv_curve_evaluation;
mod analytic_surface_poles;
mod vertex_fans;
mod legacy_brep_file_header;
mod legacy_brep_file;

fn row(key: &str, values: Vec<f64>) {
    print!("{key}");
    for value in values {
        print!("\t{value}");
    }
    println!();
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    run(std::env::args().nth(1).as_deref())
}

pub(crate) fn run(case: Option<&str>) -> Result<(), Box<dyn std::error::Error>> {
    match case {
        Some("periodic-surface-parameters") => return periodic_surface_parameters::run(),
        Some("face-loop-bands") => return face_loop_bands::run(),
        Some("face-loop-torus") => return face_loop_torus::run(),
        Some("uv-curve-evaluation") => return uv_curve_evaluation::run(),
        Some("analytic-surface-poles") => return analytic_surface_poles::run(),
        Some("vertex-fans") => return vertex_fans::run(),
        Some("vertex-fan-blends") => return vertex_fans::run_blends(0),
        Some("vertex-fan-rounds") => return vertex_fans::run_blends(1),
        Some("legacy-brep-file-header") => return legacy_brep_file_header::run(),
        Some("legacy-brep-file") => return legacy_brep_file::run(),
        Some("legacy-brep-reopen") => return legacy_brep_file::reopen(),
        _ => {}
    }
    let mut k = Kernel::default();
    for case in [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 12, 19, 20] {
        let record = face_loop_validation::make_face(case);
        let values = observe(&mut k, &record, false, false)?;
        row(&format!("loops-{case}"), values);
    }
    let mixed_clocks = face_loop_validation::make_short_face_with_mixed_clocks();
    row("loops-mixed-clocks", observe(&mut k, &mixed_clocks, false, false)?);
    Ok(())
}

fn observe(k: &mut Kernel, record: &solidcore_record::brep::Brep, partners: bool, swap: bool)
    -> Result<Vec<f64>, Box<dyn std::error::Error>>
{
    let (mut body, order) = solidcore_convert::brep::to_kernel(k, record, true)?;
    let face = order.faces[0];
    if swap {
        solidcore::topology::face::p1::swap_uv(k, &mut body, face)?;
    }
    let mut props: FaceProps<HealLoopHandle> = FaceProps::for_face(face, 0);
    let result = props.set_props_stage3_mut(k, &mut body, face, 0, HealerOpType::All);
    let mut values = vec![f64::from(result.is_ok())];
    for item in &props.loop_props {
        let orientation = match item.loop_orient {
            OrientType::Same => 1.,
            OrientType::Opposite => -1.,
            _ => 0.,
        };
        let found = props.looptree.as_ref().and_then(|tree| {
            let found = tree.find_item(tree.root()?, item.loop_).ok()??;
            Some((tree, found))
        });
        let index = |id| props.loop_props.iter().position(|candidate| candidate.loop_ == Some(id))
            .map_or(-1., |i| i as f64);
        let parent = found.as_ref().and_then(|(tree, found)| tree.item(found.parent?).ok()?.loop_);
        values.extend([item.containment.code() as f64, orientation, parent.map_or(-1., index)]);
        if partners {
            let partner = found.and_then(|(tree, found)| {
                let entry = tree.item(found.item).ok()?;
                if entry.loop_ == item.loop_ { entry.partner_loop } else { entry.loop_ }
            });
            values.push(partner.map_or(-1., index));
        }
    }
    Ok(values)
}
