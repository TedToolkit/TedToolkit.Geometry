use solidcore::eval::{EvalSurface, MAX_PARTIAL_ORDER, collapse::collapse_near, uv::{domain, project}};
use std::error::Error;

pub fn run() -> Result<(), Box<dyn Error>> {
    let surface = ring([0.; 4], standard_knots(), false);
    print!("closed-ring");
    for u in [1.25, -0.25, 3.6, 1., 1. + f64::EPSILON, -1e-17] {
        emit(&surface, [u, 0.4])?;
    }
    println!();
    let outside_once = ring([0.; 4], vec![-0.25, 0., 0., 0.25, 0.5, 0.75, 1., 1., 1.25], false);
    emit_axis("outer-once", &outside_once);
    emit_axis("ends-apart", &ring([0., 1e-6, 0., 0.], standard_knots(), false));
    emit_axis("weights-differ", &ring([0., 0., 0., 1e-6], standard_knots(), false));
    emit_axis("unclamped", &ring([0.; 4], vec![-0.5, -0.25, 0., 0.25, 0.5, 0.75, 1., 1.25, 1.5], false));
    emit_axis("closed-only-u", &surface);
    let signed = ring([0.; 4], standard_knots(), true);
    emit_axis("signed-period", &signed);
    print!("signed-ring");
    for q in [[1.125, 0.36], [-0.37, 0.65], [2.832, 0.91]] {
        emit(&signed, q)?;
    }
    println!();
    let point = surface.derivs(0.02, 0.5).ok_or("The periodic sample must evaluate")?.0;
    let uv = project(&surface, &domain(&surface), point, Some([0.98, 0.5]), 1e-9)
        .ok_or("The periodic sample must project from the opposite side")?;
    println!("seam-projection\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}\t{:.17e}",
             uv[0], uv[1], point.x, point.y, point.z);
    let EvalSurface::Nurbs(net) = surface else { unreachable!() };
    let mut controls = net.ctrl().to_vec();
    controls[..6].fill([0., 0., 0., 1.]);
    let cone = EvalSurface::nurbs(net.degree(), net.knots().clone(), net.count(), controls);
    let (normal, order) = cone.limit_along(1.2, 0., [0., 1.], 0.)?;
    println!("periodic-pole\t{order}\t{:.17e}\t{:.17e}\t{:.17e}", normal.x, normal.y, normal.z);
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let open = EvalSurface::nurbs([2, 1], [vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]], [3, 2],
        vec![[2., 0., 0., 1.], [2. * w, 2. * w, 0., w], [0., 2., 0., 1.],
             [2., 0., 3., 1.], [2. * w, 2. * w, 3. * w, w], [0., 2., 3., 1.]]);
    print!("end-span-first");
    for uv in [[0.4, 1. + 1e-15], [1. + 1e-6, 0.5], [-0.25, 1.5], [1.2, -0.3]] {
        emit_first(&open, uv)?;
    }
    println!();
    println!("end-span-higher\t{}\t{}\t{}",
        u8::from(open.second(0.4, 1. + 1e-15) == open.second(0.4, 1.)),
        u8::from(open.second(0.4, 1. + 1e-6).is_some()), u8::from(open.partials(1. + 1e-6, 0.5).is_some()));
    let EvalSurface::Nurbs(net) = outside_once else { unreachable!() };
    let forced_open = EvalSurface::nurbs_closed(net.degree(), net.knots().clone(), net.count(), net.ctrl().to_vec(), [false, false]);
    emit_axis("forced-open", &forced_open);
    print!("unclamped-end-span");
    for uv in [[1.25, 0.5], [-0.3, -0.25]] {
        emit_first(&forced_open, uv)?;
    }
    println!();
    let EvalSurface::Nurbs(net) = ring([0., 1e-6, 0., 0.], standard_knots(), false) else { unreachable!() };
    let forced_closed = EvalSurface::nurbs_closed(net.degree(), net.knots().clone(), net.count(), net.ctrl().to_vec(), [true, false]);
    emit_axis("forced-closed", &forced_closed);
    emit_near_collapse();
    Ok(())
}

fn emit_near_collapse() {
    let flat = flat_patch((0., 1.), (0., 1.), 10., 10.);
    print!("near-bilinear");
    for (uv, reach) in [
        ([1. + 1e-5, 0.5], 1e-3), ([1. + 1e-5, 0.5], 2e-4), ([1. + 1e-5, 0.5], 1e-4),
        ([1. + 1e-5, 0.5], 0.), ([1. + 1e-12, 0.5], 0.), ([-1e-5, 0.5], 1e-3),
        ([1. + 1e-6, 1. + 1e-6], 5e-5), ([1. + 1e-6, 1. + 1e-6], 4e-5),
    ] {
        print!("\t{}", near(&flat, uv, reach));
    }
    println!();
    let peak = bilinear((0., 1.), (0., 1.), [[0., 0., 0., 1.], [10., 5., 0., 1.], [0., 10., 0., 1.], [10., 5., 0., 1.]]);
    print!("near-pole");
    for reach in [1e-3, 2e-6, 0.] {
        print!("\t{}", near(&peak, [1. + 1e-6, 0.3], reach));
    }
    println!();
    let rational = bilinear((0., 1.), (0., 1.), [[0., 0., 0., 1.], [1., 0., 0., 1.], [0., 1., 0., 1.], [2., 2., 0., 2.]]);
    let one_weight = bilinear((0., 1.), (0., 1.), [[0., 0., 0., 2.], [2., 0., 0., 2.], [0., 2., 0., 2.], [2., 2., 0., 2.]]);
    println!("near-weights\t{}\t{}\t{}", near(&rational, [1.1, 0.5], 1.),
        near(&rational, [1. + 1e-12, 0.5], 0.), near(&one_weight, [1. + 1e-3, 0.5], 1.));
    let thin = flat_patch((0., 1.), (0., 1.), 10., 2e-4);
    println!("near-spent-reach\t{}\t{}\t{}", near(&thin, [1., 0.5], 3e-4),
        near(&thin, [1. + 1e-5, 0.5], 3e-4), near(&thin, [1. + 1e-5, 0.5], 4.001e-4));
    let moon = flat_patch((0.076579574233648, 14.393741175797247), (2.314966172279155, 7.627145784997975), 25.4, 25.4);
    let r = 0.355599999999977;
    let tork = flat_patch((-r, r), (-r, r), 10., 10.);
    println!("near-step\t{}\t{}\t{}", near(&moon, [2.080136380739515, 7.62716387189905], 2.54e-3),
        near(&tork, [0.35560009764949707, 2.8421709430403982e-14], 1e-3),
        near(&tork, [-0.35560009764949985, -2.0605739337042883e-14], 1e-3));
    println!("near-periodic\t{}", near(&ring([0.; 4], standard_knots(), false), [2.25, 0.4], 0.));
}

fn near(surface: &EvalSurface, uv: [f64; 2], reach: f64) -> i32 {
    collapse_near(surface, uv, reach).map_or(-1, |c| {
        let [u, v] = c.flags();
        i32::from(u) + 2 * i32::from(v)
    })
}

fn flat_patch(u: (f64, f64), v: (f64, f64), u_scale: f64, v_scale: f64) -> EvalSurface {
    let at = |u, v| [u_scale * u, v_scale * v, 0., 1.];
    bilinear(u, v, [at(u.0, v.0), at(u.1, v.0), at(u.0, v.1), at(u.1, v.1)])
}

fn bilinear(u: (f64, f64), v: (f64, f64), controls: [[f64; 4]; 4]) -> EvalSurface {
    EvalSurface::nurbs([1, 1], [vec![u.0, u.0, u.1, u.1], vec![v.0, v.0, v.1, v.1]], [2, 2], controls.to_vec())
}

fn emit_first(surface: &EvalSurface, [u, v]: [f64; 2]) -> Result<(), Box<dyn Error>> {
    let (p, su, sv) = surface.derivs(u, v).ok_or("The continued span must evaluate")?;
    for a in [p, su, sv] {
        print!("\t{:.17e}\t{:.17e}\t{:.17e}", a.x, a.y, a.z);
    }
    Ok(())
}

fn emit(surface: &EvalSurface, uv: [f64; 2]) -> Result<(), Box<dyn Error>> {
    let wrapped = surface.wrap(uv);
    print!("\t{:.17e}\t{:.17e}", wrapped[0], wrapped[1]);
    let partials = surface.partials(uv[0], uv[1]).ok_or("The wrapped partials must evaluate")?;
    for (i, row) in partials.iter().enumerate() {
        for p in row.iter().take(MAX_PARTIAL_ORDER + 1 - i) {
            print!("\t{:.17e}\t{:.17e}\t{:.17e}", p.x, p.y, p.z);
        }
    }
    Ok(())
}

fn emit_axis(name: &str, surface: &EvalSurface) {
    let [u, v] = domain(surface).period;
    let at = surface.wrap([1.25, 2.]);
    println!("{name}\t{}\t{}\t{:.17e}\t{:.17e}", u8::from(u.is_some()), u8::from(v.is_some()), at[0], at[1]);
}

fn standard_knots() -> Vec<f64> {
    vec![0., 0., 0., 0.25, 0.5, 0.75, 1., 1., 1.]
}

// Adapts the rounded square cylinder in eval/uv.rs::a_spline_closed_on_itself_is_periodic_over_its_knot_interval.
fn ring(last: [f64; 4], u_knots: Vec<f64>, signed: bool) -> EvalSurface {
    let around = [[2., 0.], [2., 2.], [-2., 2.], [-2., -2.], [2., -2.], [2., 0.]];
    let mut controls = Vec::new();
    for z in [0., 3.] {
        for (i, [x, y]) in around.iter().copied().enumerate() {
            let [dx, dy, dz, dw] = if i == 5 { last } else { [0.; 4] };
            let w = if signed { [1., -0.1, 1.2, 1.5, 0.75, 1.][i] } else { 1. } + dw;
            controls.push([(x + dx) * w, (y + dy) * w, (z + dz) * w, w]);
        }
    }
    EvalSurface::nurbs([2, 1], [u_knots, vec![0., 0., 1., 1.]], [6, 2], controls)
}
