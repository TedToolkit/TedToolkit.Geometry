use super::{casteljau_level, emit, frame, piece, sum};
use ssi::field::Bern;
use ssi::piece::{Piece, V3, cross, dot, norm, scale, sub, unit};

include!(concat!(env!("OUT_DIR"), "/ssi_separation_series.rs"));
include!(concat!(env!("OUT_DIR"), "/ssi_local_field.rs"));

pub fn run() {
    let placed = frame(false);
    let mut ac = [[-0.4,0.05,0.37,1.],[-0.1,0.8,0.22,1.],[0.35,0.15,0.5,1.],[0.65,0.9,0.35,1.]];
    let a = piece(2, 2, &ac, placed, [false; 2]);
    for (control, weight) in ac.iter_mut().zip([1.,0.75,2.,1.2]) {
        control[3] = weight;
    }
    let rational_a = piece(2, 2, &ac, placed, [false; 2]);
    let affine = piece(2, 2, &[[0.,0.,-0.15,1.],[0.2,0.9,-0.4,1.],[1.,0.3,0.1,1.],[1.2,1.2,-0.15,1.]],
        placed, [false; 2]);
    let flat = piece(2, 2, &[[0.,0.,0.,1.],[0.,1.,0.,1.],[1.,0.,0.,1.],[1.,1.,0.,1.]], placed, [false; 2]);

    let mut bc = [[0.35,0.1,0.05,1.],[0.35,0.1,0.95,1.],[0.45,0.72,0.12,1.],[0.45,0.72,1.02,1.]];
    let b = piece(2, 2, &bc, placed, [false; 2]);
    for (control, weight) in bc.iter_mut().zip([0.85,1.,1.25,1.1]) {
        control[3] = weight;
    }
    let rational_b = piece(2, 2, &bc, placed, [false; 2]);
    let w = 0.5_f64.sqrt();
    let cylinder = piece(3, 2, &[[1.,0.,0.,1.],[1.,0.,1.,1.],[1.,1.,0.,w],[1.,1.,1.,w],[0.,1.,0.,1.],[0.,1.,1.,1.]],
        placed, [false; 2]);

    let rect = (0.47, 0.55, 0.45, 0.53);
    let (s0,s1,t0,t1) = rect;
    let center = (0.5 * (s0 + s1), 0.5 * (t0 + t1));
    for (suffix, first, second, direction, seed, order) in [
        ("affine", &a, &affine, [0.,0.,1.], (0.5,0.5,0.), 3),
        ("rational-source", &rational_a, &affine, [0.,0.,1.], (0.5,0.5,0.), 6),
        ("rational-target", &b, &cylinder, [1.,0.,0.], (0.3,0.5,0.6), 6),
        ("rational-both", &rational_b, &cylinder, unit([1.,0.2,0.1]), (0.3,0.5,0.6), 6),
        ("parallel", &a, &flat, [1.,0.,0.], (0.5,0.5,0.), 6),
    ] {
        let name = format!("series-{suffix}");
        record_local(&format!("local-field-{suffix}"), first, second, direction, rect, seed, order);
        let Some(hit) = separation(first, second, direction, center, seed) else {
            emit(&name, &[0.]);
            continue;
        };
        let fields = separation_series(first, second, direction, center, hit, order).expect("separation series");
        let mut output = vec![1., order as f64];
        output.extend([hit.0, hit.1, hit.2]);
        for field in fields {
            output.extend(field.bernstein(s0-center.0,s1-center.0,t0-center.1,t1-center.1).c);
        }
        emit(&name, &output);
    }
    record_local("local-field-continued", &a, &affine, [0.,0.,1.], (-0.21,-0.13,0.31,0.41), (0.5,0.5,0.), 3);
    record_local("local-field-wide", &rational_b, &cylinder, unit([1.,0.2,0.1]), (-0.25,1.27,-0.22,1.2), (0.3,0.5,0.6), 6);
}

fn record_local(name: &str, a: &Piece, b: &Piece, direction: V3, rect: (f64, f64, f64, f64),
    seed: (f64, f64, f64), order: usize)
{
    let center = (0.5 * (rect.0 + rect.1), 0.5 * (rect.2 + rect.3));
    let field = separation(a, b, direction, center, seed).and_then(|hit| local_field(a, b, direction, rect, hit, order));
    if let Some(local) = field {
        let mut output = vec![1., order as f64, local.band, local.gradient, local.hessian];
        output.extend(local.g.c);
        emit(name, &output);
    } else {
        emit(name, &[0.]);
    }
}
