use solidcore::eval::collapse::{certified_partials, collapse, collapsed_on};
use solidcore::eval::{EvalCurve, EvalSurface, SurfaceEval, MAX_PARTIAL_ORDER};
use solidcore::math::Vec3;
use solidcore_record::brep::Surface;
use solidcore_tess::{Mesh, MeshSpec, mesh};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let box_body = solidcore_ops::make_box([0.; 3], [4., 3., 2.])?.to_record()?.0;
    let cube = evaluated(&box_body, 0.01, 30f64.sqrt())?;
    emit_at("box-corner", &cube, [0.; 3])?;
    let cylinder = solidcore_ops::make_cylinder([0.; 3], 3., 5.)?.to_record()?.0;
    emit_at("cylinder-rim", &evaluated(&cylinder, 0.01, 97f64.sqrt())?, [3., 0., 0.])?;
    let sphere = solidcore_ops::make_sphere([0.; 3], 10.)?.to_record()?.0;
    let mesh = evaluated(&sphere, 0.01, 1200f64.sqrt())?;
    emit_at("sphere-south", &mesh, [0., 0., -10.])?;
    emit_at("sphere-north", &mesh, [0., 0., 10.])?;
    let cone = solidcore_ops::make_cone([0.; 3], 3., 0., 5.)?.to_record()?.0;
    emit_at("cone-apex", &evaluated(&cone, 0.01, 97f64.sqrt())?, [0., 0., 5.])?;
    for degree in [2, 3, 4] {
        let solidcore::eval::SurfaceEval::Eval(surface, _) = SurfaceEval::new(&solidcore_convert::surface(&pole(degree))?)? else {
            return Err("The pole fixture did not produce spline derivatives".into());
        };
        print!("pole-limit-{degree}");
        for u in [0.125, 0.375, 0.625, 0.875] {
            match surface.limit_along(u, 0., [0., 1.], 0.) {
                Ok((normal, order)) => print!("\t{order}\t{:.17e}\t{:.17e}\t{:.17e}", normal.x, normal.y, normal.z),
                Err(_) => print!("\t-1\t0\t0\t0"),
            }
        }
        println!();
    }
    for (name, v) in [("signed-pole-partials", 0.5 + 1e-4), ("signed-pole-uncertain", 0.5 + 1e-9),
                      ("signed-pole-zero", 0.5)] {
        print!("{name}");
        match certified_partials(&signed_pole(), [0., v]) {
            Ok((values, errors)) => {
                print!("\t1");
                for (i, (row, bounds)) in values.iter().zip(errors).enumerate() {
                    for (p, e) in row.iter().zip(bounds).take(MAX_PARTIAL_ORDER + 1 - i) {
                        print!("\t{:.17e}\t{:.17e}\t{:.17e}\t{e:.17e}", p.x, p.y, p.z);
                    }
                }
            }
            Err(_) => print!("\t0"),
        }
        println!();
    }
    for (name, surface) in [
        ("axis-tangent", quarter_turn(5., [0.; 3], 0., false)),
        ("quadratic-cone", quarter_turn(0., [0.; 3], 0., false)),
        ("translated-cone", quarter_turn(0., [1000., -500., 200.], 0., false)),
        ("negative-cone", quarter_turn(0., [1., 2., 3.], 0., true)),
    ] {
        print!("{name}");
        for v in [0., 0.3, 0.77, 1.] {
            for dir in [[1., 0.], [1., 0.3], [0.5, -0.2]] {
                emit_direction(&surface, [0., v], dir, 0.);
            }
        }
        emit_direction(&surface, [0.5, 0.3], [0.2, 1.], 0.);
        println!();
    }
    let near = quarter_turn(0., [1., 2., 3.], 1e-9, false);
    print!("approximate-cone");
    for v in [0., 0.3, 1.] {
        for reach in [1e-6, 0.] {
            emit_direction(&near, [0., v], [1., 0.], reach);
        }
    }
    println!();
    let signed = signed_pole();
    print!("signed-normal");
    for v in [0.3, 0.5 + 1e-4, 0.5 + 1e-9, 0.5, 0.7] {
        emit_direction(&signed, [0., v], [1., 0.], 0.);
    }
    println!();
    let EvalSurface::Nurbs(net) = signed else { unreachable!() };
    print!("signed-classification");
    for (mode, reach) in [(0, 0.), (1, 0.), (1, 0.1), (1, 1e4), (2, 0.), (3, 0.)] {
        let mut controls = net.ctrl().to_vec();
        match mode {
            1 => controls[6][0] += 0.5,
            2 => controls[3] = [1., 0., 0., 0.],
            3 => controls[3] = [0.; 4],
            _ => (),
        }
        let surface = EvalSurface::nurbs(net.degree(), net.knots().clone(), net.count(), controls);
        print!("\t{}", classification(&surface, [0., 0.3], reach));
    }
    println!();
    // A row whose first four derivatives vanish but whose last control moves, from
    // eval/collapse/tests.rs::degree_five_apexes_and_rows_are_decided_on_the_net.
    let mut controls = Vec::new();
    for j in 0..6 {
        for i in 0..3 {
            let p = match (i, j) {
                (0, 5) => [0., 0., 1., 1.],
                (0, _) | (1, 0) => [0., 0., 0., 1.],
                _ => [i as f64, j as f64, (i * j + 1) as f64, 1.],
            };
            controls.push(p);
        }
    }
    let flat_start = EvalSurface::nurbs([2, 5], [vec![0., 0., 0., 1., 1., 1.],
        [vec![0.; 6], vec![1.; 6]].concat()], [3, 6], controls);
    println!("degree-five-classification\t{}\t{}", classification(&flat_start, [0., 0.], 0.),
        classification(&flat_start, [0., 0.5], 0.));
    emit_clipped_isocurve();
    emit_analytic_revolutions();
    Ok(())
}

fn emit_analytic_revolutions() {
    let identity = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]];
    let mirrored = [[-2., 0.25, 0., 30.], [0., 3., 0.4, -40.], [0.2, 0., 0.5, 50.]];
    let singular = [[1., 0., 1., 0.], [0., 1., 1., 0.], [0., 0., 0., 0.]];
    let o = [3., -2., 5., 1.];
    let rim = [13., -2., 15., 1.];
    for (name, swapped, transform) in [("analytic-cone", false, identity), ("analytic-mirrored", false, mirrored),
                                       ("analytic-swapped", true, mirrored)] {
        let surface = spun(&[o, o, rim], transform, swapped);
        print!("{name}");
        for (s, angle, ds, da) in [(0., 0., 1., 0.), (0., 0.4, 1., 0.3), (0., 6.5, 0.5, -0.2),
                                    (0., -12., 1., 0.), (0.4, -2.3, 0.2, 1.)] {
            let (uv, dir) = if swapped { ([angle, s], [da, ds]) } else { ([s, angle], [ds, da]) };
            emit_direction(&surface, uv, dir, 0.);
        }
        println!();
    }
    print!("analytic-weight");
    let signed = spun(&[o, [-3., 2., -5., -1.], rim], identity, false);
    for s in [0., 0.25, 0.5, 0.5 + 1e-9, 0.8] {
        emit_direction(&signed, [s, 0.7], [1., 0.2], 0.);
    }
    println!();
    print!("analytic-refusals");
    emit_direction(&spun(&[o, o, o, rim], identity, false), [0., 0.7], [1., 0.], 0.);
    emit_direction(&spun(&[o, o, rim], singular, false), [0., 0.7], [1., 0.], 0.);
    println!();
    print!("analytic-line-reach");
    let stretch = [[2., 0., 0., 0.], [0., 2., 0., 0.], [0., 0., 1., 0.]];
    let line = spun(&[o, rim], stretch, false);
    for (s, reach) in [(0., 0.), (0.02, 0.79), (0.02, 0.81)] {
        emit_direction(&line, [s, 0.7], [1., 0.], reach);
    }
    println!();
    print!("analytic-periodic-profile");
    let closed = spun(&[o, [5., -2., 12., 1.], [9., -2., 8., 1.], o], identity, false);
    for s in [0.2, 1.2, -0.8] {
        emit_direction(&closed, [s, 0.7], [1., 0.], 0.);
    }
    println!();
    let stepped = EvalSurface::Revolved {
        profile: EvalCurve::new(1, vec![0., 0., 0.5, 1., 1.], vec![o, o, rim]),
        origin: Vec3::new(3., -2., 5.),
        axis: Vec3::Z,
        transform: mirrored,
        swap: true,
    };
    print!("analytic-clipped-profile");
    for range in [Some((0., 0.5)), Some((0.1, 0.4)), Some((0.25, 0.75)), None, Some((2., 3.))] {
        let answer = collapsed_on(&stepped, [0.7, 0.25], 1, 0., range).map_or(-1, i32::from);
        print!("\t{answer}");
    }
    println!();
}

fn spun(controls: &[[f64; 4]], transform: [[f64; 4]; 3], swap: bool) -> EvalSurface {
    let count = controls.len();
    let knots = [vec![0.; count], vec![1.; count]].concat();
    EvalSurface::Revolved {
        profile: EvalCurve::new(count - 1, knots, controls.to_vec()),
        origin: Vec3::new(3., -2., 5.),
        axis: Vec3::Z,
        transform,
        swap,
    }
}

// eval/collapse/tests.rs::a_row_collapsed_over_part_of_its_range_is_a_pole_there.
fn emit_clipped_isocurve() {
    let mut controls = Vec::new();
    for j in 0..4 {
        for i in 0..3 {
            controls.push(match (i, j) {
                (0, 3) => [1., 2., 4., 1.],
                (0, _) => [1., 2., 3., 1.],
                _ => [1. + i as f64, 2. + j as f64, 3. + (i * j) as f64, 1.],
            });
        }
    }
    let surface = EvalSurface::nurbs([2, 2], [vec![0., 0., 0., 1., 1., 1.],
        vec![0., 0., 0., 0.5, 1., 1., 1.]], [3, 4], controls);
    print!("clipped-isocurve");
    for range in [Some((0., 0.5)), Some((0.1, 0.4)), Some((0.25, 0.75)), None, Some((-2., 0.5)),
                  Some((0.4, 0.1)), Some((0.5, 0.5)), Some((0.2, 0.2)), Some((0.99, 2.)), Some((2., 4.))] {
        let classified = collapsed_on(&surface, [0., 0.2], 1, 0., range).map_or(-1, i32::from);
        print!("\t{classified}");
    }
    println!();
}

fn classification(surface: &EvalSurface, uv: [f64; 2], reach: f64) -> i32 {
    collapse(surface, uv, reach).map_or(-1, |c| {
        let [u, v] = c.flags();
        i32::from(u) + 2 * i32::from(v)
    })
}

fn emit_direction(surface: &EvalSurface, uv: [f64; 2], direction: [f64; 2], reach: f64) {
    print!("\t{}", classification(surface, uv, reach));
    match surface.limit_along(uv[0], uv[1], direction, reach) {
        Ok((n, order)) => print!("\t{order}\t{:.17e}\t{:.17e}\t{:.17e}", n.x, n.y, n.z),
        Err(_) => print!("\t-1\t0\t0\t0"),
    }
}

// The axis-tangent and conical quadratics in eval/pole/tests.rs, including its tolerance row.
fn quarter_turn(mid_height: f64, offset: [f64; 3], spread: f64, negative: bool) -> EvalSurface {
    let profile = [(0., 0.), (0., mid_height), (10., 10.)];
    let arc = [([1., 0.], 1.), ([1., 1.], std::f64::consts::FRAC_1_SQRT_2), ([0., 1.], 1.)];
    let mut controls = Vec::new();
    for (j, ([x, y], w)) in arc.into_iter().enumerate() {
        for (i, (r, z)) in profile.into_iter().enumerate() {
            let shift = if i == 2 { 0. } else if j == 1 { -spread } else { spread };
            let w = if negative { -w } else { w };
            controls.push([w * (offset[0] + r * x) + w * shift, w * (offset[1] + r * y),
                           w * (offset[2] + z), w]);
        }
    }
    let knots = vec![0., 0., 0., 1., 1., 1.];
    EvalSurface::nurbs([2, 2], [knots.clone(), knots], [3, 3], controls)
}

// From eval/pole/tests.rs, with the apex row projected through a nearly vanishing weight.
fn signed_pole() -> EvalSurface {
    let profile = [(0., 0.), (0., 5.), (10., 10.)];
    let arc = [([1., 0.], 1.), ([1., 1.], std::f64::consts::FRAC_1_SQRT_2), ([0., 1.], 1.)];
    let mut controls = Vec::new();
    for (j, ([x, y], w)) in arc.into_iter().enumerate() {
        for (i, (r, z)) in profile.into_iter().enumerate() {
            let w = if i == 0 { [1., -1., 1.][j] } else { w };
            controls.push([w * (3. + r * x), w * (-2. + r * y), w * (5. + z), w]);
        }
    }
    let knots = vec![0., 0., 0., 1., 1., 1.];
    EvalSurface::nurbs([2, 2], [knots.clone(), knots], [3, 3], controls)
}

fn evaluated(body: &solidcore_record::brep::Brep, chord: f64, size: f64) -> Result<Mesh, Box<dyn Error>> {
    let (plan, stats) = mesh(body, &MeshSpec { chord, size: Some(2.), min_angle: 25. }, size, None)?;
    let (mesh, refused) = plan.evaluate();
    if !stats.unmeshed.is_empty() || !refused.is_empty() {
        return Err(format!("Corner normal evaluation refused faces: {stats:?}, {refused:?}").into());
    }
    Ok(mesh)
}

fn emit_at(key: &str, mesh: &Mesh, at: [f64; 3]) -> Result<(), Box<dyn Error>> {
    let mut normals: Vec<_> = mesh.positions.iter().zip(&mesh.normals)
        .filter(|(p, _)| (p.x - at[0]).hypot(p.y - at[1]).hypot(p.z - at[2]) < 1e-10)
        .map(|(_, n)| [n.x, n.y, n.z]).collect();
    normals.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])).then(a[2].total_cmp(&b[2])));
    normals.dedup_by(|a, b| a.iter().zip(b.iter()).all(|(x, y)| (x - y).abs() < 1e-10));
    if normals.is_empty() { return Err(format!("Missing corner normals for {key}").into()); }
    print!("{key}");
    for n in normals { print!("\t{:.17e}\t{:.17e}\t{:.17e}", n[0], n[1], n[2]); }
    println!();
    Ok(())
}

pub(crate) fn pole(degree: usize) -> Surface {
    let points = (0..3).map(|i| (0..=degree).map(|j| {
        let power = f64::from(u8::from(j == degree));
        [i as f64 * 0.5 * power, f64::from(u8::from(i == 2)) * power, j as f64 / degree as f64]
    }).collect()).collect();
    Surface::Spline {
        u_knots: vec![0., 0., 0., 1., 1., 1.], v_knots: [vec![0.; degree + 1], vec![1.; degree + 1]].concat(), points,
    }
}
