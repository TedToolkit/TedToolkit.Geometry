use solidcore_ops::outline::{self, Piece};
use solidcore_record::Vec2;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_1_SQRT_2};

pub(super) fn run() {
    let quarters: Vec<_> = (0..4).map(|i| quarter(f64::from(i)*FRAC_PI_2)).collect();
    output("round", outline::tidy_silhouette(quarters.clone()));
    output("as-arc", outline::tidy_silhouette(vec![quarters[0].clone()]));
    output("backwards", outline::tidy_silhouette(quarters.iter().rev().cloned().collect()));
    output("tiny", outline::tidy_silhouette(vec![arc(0.,1e-10)]));
    let flat = Piece::Conic { a: p(0.,0.), apex: p(4.,0.), b: p(2.,0.), rho: 0.4 };
    let distant = Piece::Point(p(15.,30.));
    output("flat-and-point", outline::tidy_silhouette(vec![flat.clone(), distant.clone()]));
    let spline = Piece::Spline {
        pts: vec![p(2.,0.),p(2.,1.),p(0.,1.),p(-2.,1.),p(-2.,0.)],
        control: true, degree: 2, periodic: false,
        nurbs: Some((vec![0.,0.,0.,0.4,0.4,1.,1.,1.],vec![2.,2.*FRAC_1_SQRT_2,2.,FRAC_1_SQRT_2,0.5])),
    };
    let smooth = Piece::Spline {
        pts: vec![p(0.,0.),p(1.,1.),p(2.,0.),p(3.,1.)], control: true, degree: 2, periodic: false,
        nurbs: Some((vec![0.,0.,0.,0.5,1.,1.,1.],vec![1.;4])),
    };
    let oversized = Piece::Spline {
        pts: vec![p(0.,0.),p(1.,1.),p(2.,0.)], control: true, degree: 2, periodic: false,
        nurbs: Some((vec![0.,0.,0.,1.,1.,1.],vec![1.,1e8,1.])),
    };
    output("stretch", outline::tidy_stretch(vec![distant.clone(), spline.clone(), smooth, oversized, flat]));
    output("silhouette-spline", outline::tidy_silhouette(vec![spline]));

    let open = Piece::Spline { pts: vec![p(3.,2.+2e-6),p(0.2,0.3),p(1e-6,0.)], control: false,
        degree: 2, periodic: false, nurbs: None };
    let periodic = Piece::Spline { pts: vec![p(3.,2.+2e-6),p(0.2,0.3),p(1e-6,0.)], control: true,
        degree: 2, periodic: true, nurbs: None };
    let conic = Piece::Conic { a: p(2.+2e-6,1.), apex: p(3.,1.), b: p(3.,2.), rho: 0.4 };
    output("snap", outline::meet_at_shared_ends(vec![Piece::Line(p(0.,0.),p(1.,0.)),
        Piece::Arc { c: p(1.,1.), a: p(1.+2e-6,0.), b: p(2.,1.) },
        conic.clone(), open.clone(), periodic.clone()], 1e-5));
    output("arcs", outline::drop_coincident(vec![arc(0.,5e-8),arc(5e-8,0.),arc(0.,5e-8)], 1e-7));

    let ellipse = Piece::Ellipse { c: p(1.,2.), major: p(1.,6.), minor: 1. };
    let reversed_ellipse = Piece::Ellipse { c: p(1.,2.), major: p(1.,-2.), minor: 1. };
    let rev_conic = Piece::Conic { a: p(3.,2.), apex: p(3.,1.), b: p(2.+2e-6,1.), rho: 0.4 };
    let mut rev_open = open.clone();
    if let Piece::Spline { pts, .. } = &mut rev_open { pts.reverse(); }
    let circle = Piece::Circle(p(5.,5.), 1.);
    output("coincidence", outline::drop_coincident(vec![
        circle.clone(), Piece::Line(p(2.,0.),p(0.,0.)), Piece::Line(p(3.,0.),p(1.,0.)),
        Piece::Line(p(7.,0.),p(8.,0.)), Piece::Line(p(0.,1.),p(1.,1.)), circle.clone(),
        ellipse.clone(), reversed_ellipse, conic.clone(), rev_conic, open.clone(), rev_open, periodic,
        distant.clone(), distant.clone(),
    ], 1e-8));
    let line = Piece::Line(p(0.,0.),p(4.,0.));
    let ellipse_at = |a| solidcore::eval::outline::pieces::ellipse_point(
        solidcore::math::Vec2::new(1.,2.), solidcore::math::Vec2::new(1.,6.), 1., a);
    let point = ellipse_at(0.37);
    super::row("outline-ellipse-evaluate", [point.x,point.y]);
    super::row("outline-near", [
        (&line,p(2.,0.00001),1e-4),(&line,p(4.002,0.),1e-3),
        (&circle,p(5.,6.),1e-9),(&circle,p(5.,5.),1e-6),
        (&arc(0.,FRAC_PI_2),p(FRAC_1_SQRT_2,FRAC_1_SQRT_2),1e-9),
        (&arc(0.,FRAC_PI_2),p(-1.,0.),1e-9),
        (&quarters[0],p(FRAC_1_SQRT_2,FRAC_1_SQRT_2),1e-9),(&quarters[0],p(-1.,0.),1e-9),
        (&ellipse,p(point.x,point.y),1e-9),(&ellipse,p(1.,2.),1e-9),
        (&distant,p(15.,30.),1.),(&open,p(0.2,0.3),1.),
    ].into_iter().map(|(curve,point,tolerance)| f64::from(outline::near(curve,point,tolerance))));
}

fn p(x: f64, y: f64) -> Vec2 { Vec2::new(x,y) }

fn arc(start: f64, end: f64) -> Piece {
    Piece::Arc { c: Vec2::ZERO, a: p(start.cos(),start.sin()), b: p(end.cos(),end.sin()) }
}

fn quarter(start: f64) -> Piece {
    let at = |t: f64| p(t.cos(),t.sin());
    Piece::Conic { a: at(start), apex: at(start+FRAC_PI_4)*(1./FRAC_1_SQRT_2),
        b: at(start+FRAC_PI_2), rho: FRAC_1_SQRT_2/(1.+FRAC_1_SQRT_2) }
}

fn output(name: &str, pieces: Vec<Piece>) {
    let mut rows = vec![pieces.len() as f64];
    for piece in pieces {
        match piece {
            Piece::Point(p) => rows.extend([0.,p.x,p.y]),
            Piece::Line(a,b) => rows.extend([1.,a.x,a.y,b.x,b.y]),
            Piece::Circle(c,r) => rows.extend([2.,c.x,c.y,r]),
            Piece::Arc { c,a,b } => rows.extend([3.,c.x,c.y,a.x,a.y,b.x,b.y]),
            Piece::Conic { a,apex,b,rho } => rows.extend([4.,a.x,a.y,apex.x,apex.y,b.x,b.y,rho]),
            Piece::Ellipse { c,major,minor } => rows.extend([5.,c.x,c.y,major.x,major.y,minor]),
            Piece::Spline { pts,control,degree,periodic,nurbs } => {
                rows.extend([6.,f64::from(degree),f64::from(control),f64::from(periodic),pts.len() as f64]);
                rows.extend(pts.into_iter().flat_map(|p| [p.x,p.y]));
                let (knots,weights) = nurbs.unwrap_or_default();
                rows.extend([knots.len() as f64,weights.len() as f64]);
                rows.extend(knots);
                rows.extend(weights);
            }
        }
    }
    super::row(&format!("outline-{name}"), rows);
}
