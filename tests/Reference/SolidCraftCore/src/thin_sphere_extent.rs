// Replays the directed pole crossings in SolidCore eval/form.rs::extent.

use solidcore::eval::{Curve, Frame, Surface, form::extent};
use std::{error::Error, f64::consts::FRAC_PI_2};

fn main() -> Result<(), Box<dyn Error>> {
    let radius = 0.05;
    let sphere = Surface::Sphere {
        frame: Frame { origin: [0.; 3], x_axis: [1., 0., 0.], y_axis: [0., 1., 0.] },
        radius,
    };
    let meridian = |angle: f64| Curve::Circle {
        frame: Frame { origin: [0.; 3], x_axis: [angle.cos(), angle.sin(), 0.], y_axis: [0., 0., 1.] },
        radius,
    };
    let a = meridian(0.3);
    let b = meridian(0.9);
    let interval = [-FRAC_PI_2, FRAC_PI_2];
    for (name, reach, first, second) in [
        ("thin-exact", 0., &a, &b),
        ("just-outside-band", 0.0046, &a, &b),
        ("just-inside-band", 0.0048, &a, &b),
        ("thin", 0.2, &a, &b),
        ("thin-opposite-side", 0.2, &b, &a),
    ] {
        if let Some([[u0, u1], [v0, v1]]) =
            extent(&sphere, &[vec![(first, interval, true), (second, interval, false)]], reach)?
        {
            println!("{name}\t1\t{u0:.17}\t{u1:.17}\t{v0:.17}\t{v1:.17}");
        } else {
            println!("{name}\t0");
        }
    }
    Ok(())
}
